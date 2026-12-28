"""A finite element model of one half of a wing, solved with CalculiX.

The skin, the web, and the spar caps are shells, and the foam core is solid. A wing with ribs
has them as shells. The root is clamped. x points aft, y to the tip, and z up, in SI units.
"""

import math
import os
import shlex
import subprocess
import tempfile
import tomllib
from dataclasses import dataclass
from itertools import product
from pathlib import Path

DATA = Path(__file__).parents[2] / "data" / "materials.toml"
# The command that starts CalculiX.
CALCULIX = shlex.split(os.environ.get("CALCULIX", "ccx"))
# Between the caps, divided by the airfoil thickness, as in `src/structure/style.rs`.
DEPTH_RATIO = 0.85
# Height of the strip of web that stands for a spar cap, divided by the airfoil thickness.
CAP_HEIGHT = 0.05
# Elements along the half span, along the chord in front of the web and behind it, and from the
# lower skin to the upper one. The caps fill the second row of the web and the fifth.
SPAN, FRONT, REAR, ROWS = 20, 6, 6, 6
CAP_ROWS = (1, 4)


def _materials():
    with open(DATA, "rb") as file:
        groups = tomllib.load(file)
    return {f"{g}.{k}": entry["value"] for g, group in groups.items() for k, entry in group.items()}


M = _materials()


@dataclass(frozen=True)
class Material:
    """Stiffness along the span, across it, and in shear."""

    along: float
    across: float
    shear: float


def _cloth(name):
    modulus = M[f"{name}.modulus"]
    return Material(modulus, modulus, M[f"{name}.shear_modulus"])


BALSA = Material(M["balsa.modulus"], M["balsa.modulus"], M["balsa.shear_modulus"])
SHEETING = Material(BALSA.along / 100, BALSA.across, BALSA.shear)
"""Balsa skin buckles early, so it carries no bending here, as in mainspar."""
WOOD_WEB = Material(BALSA.along / 30, BALSA.along, BALSA.shear)
"""Its grain is upright. Across the grain, balsa has a few percent of its stiffness."""
CLOTH = _cloth("carbon_laminate")
CLOTH_45 = Material(14e9, 14e9, M["carbon_laminate.shear_modulus_45"])
"""Cloth with its fibres at 45 degrees, stretched between them. Its stiffness follows from that of
the cloth."""
CAPS = Material(M["carbon_caps.modulus"], 8e9, 4e9)
SPRUCE = Material(M["spruce.modulus"], 0.5e9, 0.6e9)
FOAM = Material(M["foam.modulus"], M["foam.modulus"], M["foam.shear_modulus"])


@dataclass(frozen=True)
class Style:
    skin: Material
    web: Material
    caps: Material
    web_place: float
    """Fraction of the chord. For a shell it is an assumption."""
    closed: bool
    """The skin goes all the way around the airfoil. Otherwise it ends at the web."""


STYLES = {
    "shell": Style(CLOTH, CLOTH_45, CAPS, 0.30, True),
    "carbon-spar-ribs": Style(
        CLOTH, CLOTH_45, CAPS, M["practice.nose_box_coverage"], False
    ),
    "wood-ribs": Style(
        SHEETING, WOOD_WEB, SPRUCE, M["practice.wood_sheeting_coverage"], False
    ),
}


def half_thickness(x):
    """Of a NACA airfoil with four digits, for a chord and a thickness of one."""
    return 5 * (0.2969 * math.sqrt(x) + x * (-0.1260 + x * (-0.3516 + x * (0.2843 - 0.1036 * x))))


@dataclass(frozen=True)
class Wing:
    """The straight tapered wing of an aircraft, from its `design` and `wing_flex`."""

    style: Style
    half_span: float
    root_chord: float
    tip_chord: float
    thickness: float
    camber: float
    skin: float
    cap_areas: tuple
    """Of one cap, at equal steps from the root to the tip."""
    web_thicknesses: tuple

    def chord(self, y):
        """`y` is a share of the half span."""
        return self.root_chord + (self.tip_chord - self.root_chord) * y


def wing_of(aircraft, style):
    wing, spar = aircraft.design.wing, aircraft.wing_flex.spar
    return Wing(
        style=STYLES[style],
        half_span=wing.surface.span / 2,
        root_chord=wing.surface.root_chord,
        tip_chord=wing.surface.tip_chord,
        thickness=wing.surface.thickness_ratio,
        camber=wing.camber,
        skin=wing.skin,
        cap_areas=tuple(part["cap_area"] for part in spar),
        web_thicknesses=tuple(part["web_thickness"] for part in spar),
    )


class Mesh:
    """Elements of second order on a grid of `(i, j, k)`: aft, to the tip, and up. The corners of
    the elements have even numbers, and the nodes between them one odd number."""

    def __init__(self, wing):
        self.wing = wing
        self.web = 2 * FRONT
        self.last = self.web + (2 * REAR if wing.style.closed else 0)
        self.numbers, self.places = {}, []
        self.elements = []
        """Type, material, thickness, and nodes of each group of elements."""
        cap = DEPTH_RATIO / 2 / half_thickness(wing.style.web_place)
        edges = [cap - CAP_HEIGHT, cap + CAP_HEIGHT]
        self.levels = [-1.0, -edges[1], -edges[0], 0.0, *edges, 1.0]

    def node(self, i, j, k):
        """The upper and the lower skin meet at the nose, and at the trailing edge."""
        if i == 0 or (self.wing.style.closed and i == self.last):
            k = ROWS
        if (i, j, k) not in self.numbers:
            self.places.append(self._place(i, j, k))
            self.numbers[i, j, k] = len(self.places)
        return self.numbers[i, j, k]

    def _place(self, i, j, k):
        wing, web = self.wing, self.wing.style.web_place
        # Short elements at the nose, where the airfoil bends most.
        x = web * (i / self.web) ** 2 if i <= self.web else (
            web + (1 - web) * (i - self.web) / (self.last - self.web)
        )
        low, high = self.levels[k // 2], self.levels[(k + 1) // 2]
        y = j / (2 * SPAN)
        chord = wing.chord(y)
        z = wing.camber * _camber_line(x) + wing.thickness * half_thickness(x) * (low + high) / 2
        # The quarter chord is straight.
        return (x - 0.25) * chord, y * wing.half_span, z * chord

    def shell(self, material, thickness, corner, first, second):
        """A shell element from a corner along two directions of the grid."""
        at = lambda a, b: self.node(*(c + a * f + b * s for c, f, s in zip(corner, first, second)))
        ring = [(0, 0), (2, 0), (2, 2), (0, 2), (1, 0), (2, 1), (1, 2), (0, 1)]
        nodes = [at(a, b) for a, b in ring]
        self.elements.append(("S8R", material, thickness, nodes))

    def solid(self, material, i, j, k):
        ring = [(0, 0), (2, 0), (2, 2), (0, 2)]
        sides = [(1, 0), (2, 1), (1, 2), (0, 1)]
        nodes = [(a, b, 0) for a, b in ring] + [(a, b, 2) for a, b in ring]
        nodes += [(a, b, 0) for a, b in sides] + [(a, b, 2) for a, b in sides]
        nodes += [(a, b, 1) for a, b in ring]
        nodes = [self.node(i + a, j + b, k + c) for a, b, c in nodes]
        self.elements.append(("C3D20R", material, None, nodes))


def _camber_line(x):
    peak = 0.4
    if x < peak:
        return x * (2 * peak - x) / peak**2
    return (1 - 2 * peak + x * (2 * peak - x)) / (1 - peak) ** 2


def mesh_of(wing):
    mesh, style = Mesh(wing), wing.style
    aft, out, up = (1, 0, 0), (0, 1, 0), (0, 0, 1)
    cells = range(0, mesh.last, 2)
    # Where the upper and the lower skin meet, there is no room for foam or a rib.
    filled = [i for i in cells if i > 0 and not (style.closed and i == mesh.last - 2)]
    rows = range(0, 2 * ROWS, 2)
    for strip in range(SPAN):
        j, y = 2 * strip, (strip + 0.5) / SPAN
        for i, k in product(cells, (0, 2 * ROWS)):
            mesh.shell(style.skin, wing.skin, (i, j, k), aft, out)
        cap_height = CAP_HEIGHT * 2 * half_thickness(style.web_place)
        cap = _at(wing.cap_areas, y) / (cap_height * wing.thickness * wing.chord(y))
        for row, k in enumerate(rows):
            if row in CAP_ROWS:
                mesh.shell(style.caps, cap, (mesh.web, j, k), out, up)
            else:
                web = _at(wing.web_thicknesses, y)
                mesh.shell(style.web, web, (mesh.web, j, k), out, up)
        if style.closed:
            for i, k in product(filled, rows):
                mesh.solid(FOAM, i, j, k)
    if not style.closed:
        ribs = max(1, round(wing.half_span / M["practice.rib_spacing"]))
        stations = {2 * round(SPAN * rib / ribs) for rib in range(1, ribs + 1)}
        for j, i, k in product(stations, filled, rows):
            mesh.shell(BALSA, M["practice.rib_thickness"], (i, j, k), aft, up)
    return mesh


def _at(values, y):
    """Between two of the values that lie at equal steps from the root to the tip."""
    place = y * (len(values) - 1)
    low = int(place)
    return values[low] + (values[low + 1] - values[low]) * (place - low)


def lift_strips(wing, lift):
    """Lift of each strip of one half by the method of Schrenk, for the `lift` of both."""

    def ellipse(y):
        return (y * math.sqrt(1 - y * y) + math.asin(y)) * 2 / math.pi

    strips = []
    for strip in range(SPAN):
        inner, outer = strip / SPAN, (strip + 1) / SPAN
        mean_chord = (wing.root_chord + wing.tip_chord) / 2
        chords = wing.chord((inner + outer) / 2) / mean_chord / SPAN
        strips.append(lift / 4 * (chords + ellipse(outer) - ellipse(inner)))
    return strips


@dataclass(frozen=True)
class Movement:
    """What CalculiX finds."""

    tip_rise: float
    """In metres, with the lift at the web."""
    twist: float
    """In radians at `TWIST_AT`, for a torque of 1 N m on the tip."""


TWIST_AT = 0.9
"""Share of the half span where the twist is read, away from the forces at the tip."""


def solve(wing, lift):
    mesh = mesh_of(wing)
    middle = ROWS
    rise = {}
    for strip, force in enumerate(lift_strips(wing, lift)):
        for j, share in zip(range(2 * strip, 2 * strip + 3), (1 / 6, 4 / 6, 1 / 6)):
            node = mesh.node(mesh.web, j, middle)
            rise[node] = rise.get(node, 0.0) + force * share
    tip = 2 * SPAN
    arm = wing.style.web_place * wing.tip_chord
    # Up at the nose and down at the web, which turns the nose up.
    twist = {mesh.node(0, tip, middle): 1 / arm, mesh.node(mesh.web, tip, middle): -1 / arm}
    read = round(TWIST_AT * SPAN) * 2
    nose, web = mesh.node(0, read, middle), mesh.node(mesh.web, read, middle)
    end = mesh.node(mesh.web, tip, middle)
    root = [number for (_, j, _), number in mesh.numbers.items() if j == 0]
    risen, turned = _run(_input(mesh, root, [rise, twist], [nose, web, end]))
    distance = wing.style.web_place * wing.chord(read / tip)
    return Movement(risen[end], (turned[nose] - turned[web]) / distance)


def _input(mesh, root, cases, printed):
    lines = ["*NODE"]
    lines += [f"{n},{x:.9g},{y:.9g},{z:.9g}" for n, (x, y, z) in enumerate(mesh.places, 1)]
    groups, materials = {}, {}
    for number, (kind, material, thickness, nodes) in enumerate(mesh.elements, 1):
        groups.setdefault((kind, material, thickness), []).append((number, nodes))
        materials.setdefault(material, f"M{len(materials)}")
    for index, ((kind, _, _), members) in enumerate(groups.items()):
        lines.append(f"*ELEMENT,TYPE={kind},ELSET=E{index}")
        for number, nodes in members:
            values = [number, *nodes]
            # A line holds at most 16 numbers.
            lines += [",".join(map(str, values[:15])) + ("," if len(values) > 15 else "")]
            lines += [",".join(map(str, values[15:]))] if len(values) > 15 else []
    for material, name in materials.items():
        along, across, shear = material.along, material.across, material.shear
        # Moduli along the span, and in the other two directions, three ratios of Poisson, and
        # three shear moduli.
        numbers = [along, across, across, 0.05, 0.05, 0.05, *[shear] * 3]
        lines += [f"*MATERIAL,NAME={name}", "*ELASTIC,TYPE=ENGINEERING CONSTANTS"]
        lines += [",".join(f"{n:.6g}" for n in numbers[:8]) + ",", f"{numbers[8]:.6g},293"]
    # Without this, the first direction of a shell follows from the angle that it stands at.
    lines += ["*ORIENTATION,NAME=SPAN,SYSTEM=RECTANGULAR", "0,1,0,0,0,1"]
    for index, (kind, material, thickness) in enumerate(groups):
        name = materials[material]
        if kind == "S8R":
            lines += [f"*SHELL SECTION,ELSET=E{index},MATERIAL={name},ORIENTATION=SPAN"]
            lines += [f"{thickness:.6g}"]
        else:
            lines += [f"*SOLID SECTION,ELSET=E{index},MATERIAL={name}"]
    lines += ["*NSET,NSET=READ", *map(str, printed)]
    lines += ["*BOUNDARY", *(f"{node},1,6" for node in root)]
    for forces in cases:
        lines += ["*STEP", "*STATIC", "*CLOAD,OP=NEW"]
        lines += [f"{node},3,{force:.9g}" for node, force in forces.items()]
        lines += ["*NODE PRINT,NSET=READ", "U", "*END STEP"]
    return "\n".join([*lines, ""])


def _run(text):
    """How far each printed node moves up, for each load case."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:
        (Path(folder) / "wing.inp").write_text(text)
        run = subprocess.run([*CALCULIX, "wing"], cwd=folder, capture_output=True, text=True)
        if run.returncode or "*ERROR" in run.stdout:
            raise RuntimeError(run.stdout[-2000:])
        output = (Path(folder) / "wing.dat").read_text()
    cases = []
    for line in output.splitlines():
        if "displacements" in line:
            cases.append({})
        elif len(row := line.split()) == 4:
            cases[-1][int(row[0])] = float(row[3])
    return cases
