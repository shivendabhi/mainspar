"""Runs a wing in CalculiX, and reads its movement, its strains, and its buckling factor."""

from __future__ import annotations

import os
import re
import shlex
import subprocess
import tempfile
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ._wing import SKIN_STRENGTH, Element, Fineness, Material, Mesh, Wing

CLAMPED = 0.1
"""Share of the half span next to the root whose strains are left out, because the clamp disturbs
them."""
GRAVITY = 9.80665
TWIST_AT = 0.9
"""Share of the half span where the twist is read, away from the forces at the tip."""


FOR_BUCKLING = Fineness(span=60, bay=8, rear=6)
"""Buckling needs shorter elements along the span than strains do."""
STRIPS = 200
"""Along the half span, for the twist by the formula."""


@dataclass(frozen=True)
class WingTest:
    """The wing of an aircraft in CalculiX. The loads at which it fails are lifts, divided by the
    ultimate lift."""

    bending: float
    """Stiffness, divided by what the formula gives for the same parts."""
    twist: float
    """The same for the stiffness against twist."""
    strength: dict[str, float]
    """The load at which each part breaks or buckles by itself. The names are those of the parts
    of the mesh, with `, tension` for the side that is pulled."""
    formula: float
    """The load at which the first part fails by the formulas."""


def test_wing(study: Any, aircraft: Any, fineness: Fineness = Fineness()) -> WingTest:
    """Bends the wing with its ultimate lift, and twists it."""
    mesh, flex = Mesh(Wing.of(study, aircraft), fineness), aircraft.wing_flex
    wing = mesh.wing
    tip, read = 2 * mesh.span, 2 * round(TWIST_AT * mesh.span)
    arm = wing.style.web_place * wing.tip_chord
    # Up at the nose and down at the web, which turns the nose up.
    torque = {mesh.node(0, tip): 1 / arm, mesh.node(mesh.web, tip): -1 / arm}
    nose, web, end = mesh.node(0, read), mesh.node(mesh.web, read), mesh.node(mesh.web, tip)
    loaded = [
        number
        for number, element in enumerate(mesh.elements, 1)
        if element.y > CLAMPED and _carries(wing, element.part)
    ]
    movement, strains = ["*NODE PRINT,NSET=READ", "U"], ["*EL PRINT,ELSET=LOADED", "E"]
    text = [
        *model(mesh.places, mesh.elements),
        *["*NSET,NSET=READ", *map(str, (nose, web, end))],
        *["*ELSET,ELSET=LOADED", *map(str, loaded)],
        *_clamp(mesh),
        *step("*STATIC", _lift(mesh, flex.ultimate_lift), movement + strains),
        *step("*STATIC", torque, movement),
    ]
    tables = blocks(run(text))
    risen, turned = (
        {int(node): float(z) for node, _, _, z in rows}
        for title, rows in tables
        if title.startswith("displacements")
    )
    strain = next(rows for title, rows in tables if title.startswith("strains"))
    twist = (turned[nose] - turned[web]) / (wing.style.web_place * wing.chord(read / tip))
    level = aircraft.takeoff_mass * GRAVITY / flex.ultimate_lift
    return WingTest(
        bending=flex.ratios.bending * flex.tip_rise / (risen[end] * level),
        twist=flex.ratios.twist * _twist(wing, flex.torsion_stiffness, read / tip) / twist,
        strength=_strength(mesh, strain),
        formula=min(own["strength"] for own in flex.spar[:-1] if own["fraction"] >= CLAMPED),
    )


def _twist(wing: Wing, root_stiffness: float, end: float) -> float:
    """By the formula, in radians at a share of the half span, for 1 N m on the tip."""
    step = end / STRIPS
    chords = (wing.chord((strip + 0.5) * step) / wing.root_chord for strip in range(STRIPS))
    return sum(step * wing.half_span / (root_stiffness * chord**3) for chord in chords)


def buckling_factor(study: Any, aircraft: Any, fineness: Fineness = FOR_BUCKLING) -> float:
    """The lift at which the first part of the wing buckles, divided by the ultimate lift."""
    mesh = Mesh(Wing.of(study, aircraft), fineness)
    lift = _lift(mesh, aircraft.wing_flex.ultimate_lift)
    text = model(mesh.places, mesh.elements) + _clamp(mesh)
    return first_factor(text + step("*BUCKLE\n4", lift, []))


def first_factor(text: list[str]) -> float:
    """The lowest buckling factor above zero of a model with a buckling step."""
    found = re.findall(r"^\s+\d+\s+(\S+)\s*$", run(text), re.MULTILINE)
    return min(factor for factor in map(float, found) if factor > 0)


def _lift(mesh: Mesh, ultimate: float) -> dict[int, float]:
    """Forces up on the web that bend the wing like its lift."""
    forces: dict[int, float] = defaultdict(float)
    for strip, force in enumerate(mesh.wing.lift_strips(ultimate, mesh.span)):
        for j, share in enumerate((1 / 6, 4 / 6, 1 / 6), 2 * strip):
            forces[mesh.node(mesh.web, j)] += force * share
    return forces


def _strength(mesh: Mesh, rows: list[list[str]]) -> dict[str, float]:
    """Each part of the wing at its limit, from the strains at the points of every element."""
    sums: dict[int, list[float]] = defaultdict(lambda: [0.0, 0.0, 0.0])
    # Along the span first, and then across it. The name of these directions comes last.
    for element, _, along, _, _, across, *_ in rows:
        total = sums[int(element)]
        for place, value in enumerate((1.0, float(along), float(across))):
            total[place] += value
    wing, style = mesh.wing, mesh.wing.style
    strength: dict[str, float] = {}
    for number, (count, along, shear) in sums.items():
        element = mesh.elements[number - 1]
        strain, part = along / count, element.part
        if part == "web":
            limit = wing.spar_at("web_stress", element.y) / (2 * style.web.shear)
            share = abs(shear / count) / limit
        else:
            if part.endswith("cap"):
                limit = style.cap_strength / style.caps.along
            elif strain < 0:
                limit = wing.spar_at("skin_strain", element.y)
            else:
                limit = SKIN_STRENGTH / style.skin.along
            if (strain > 0) != part.startswith("lower"):
                continue
            share = abs(strain) / limit
            part += ", tension" if strain > 0 else ""
        strength[part] = min(strength.get(part, float("inf")), 1 / share)
    return strength


def model(places: list[tuple[float, float, float]], elements: list[Element]) -> list[str]:
    """Nodes, elements, and materials, as lines of an input file. Materials and shells have y as
    their first direction."""
    lines = ["*NODE"]
    lines += [f"{n},{x:.9g},{y:.9g},{z:.9g}" for n, (x, y, z) in enumerate(places, 1)]
    groups: dict[Any, list[tuple[int, list[int]]]] = defaultdict(list)
    for number, element in enumerate(elements, 1):
        groups[element.kind, element.layers].append((number, element.nodes))
    for index, ((kind, _), members) in enumerate(groups.items()):
        lines.append(f"*ELEMENT,TYPE={kind},ELSET=E{index}")
        for number, nodes in members:
            values = list(map(str, [number, *nodes]))
            # A line holds at most 16 numbers.
            lines += [",".join(values[:15]) + ","] if len(values) > 15 else []
            lines.append(",".join(values[15:] if len(values) > 15 else values))
    materials = dict.fromkeys(layer.material for _, layers in groups for layer in layers)
    names = {material: f"M{index}" for index, material in enumerate(materials)}
    for material, name in names.items():
        lines += [f"*MATERIAL,NAME={name}", *_elastic(material)]
    # Without this, the first direction of a shell follows from the angle that it stands at.
    lines += ["*ORIENTATION,NAME=SPAN,SYSTEM=RECTANGULAR", "0,1,0,0,0,1"]
    for index, (kind, layers) in enumerate(groups):
        section = "*SOLID SECTION" if kind == "C3D20R" else "*SHELL SECTION"
        name = names[layers[0].material]
        if len(layers) > 1:
            lines.append(f"{section},ELSET=E{index},COMPOSITE")
            lines += [f"{own.thickness:.6g},,{names[own.material]},SPAN" for own in layers]
        else:
            lines.append(f"{section},ELSET=E{index},MATERIAL={name},ORIENTATION=SPAN")
            lines += [f"{layers[0].thickness:.6g}"] if kind == "S8R" else []
    return lines


def _clamp(mesh: Mesh) -> list[str]:
    return ["*BOUNDARY", *(f"{node},1,6" for node in mesh.root())]


def _carries(wing: Wing, part: str) -> bool:
    """Whether the formulas give the part a limit."""
    if part.endswith("skin"):
        return wing.spar[0]["skin_strain"] is not None
    return part == "web" or part.endswith("cap")


def _elastic(material: Material) -> list[str]:
    """Moduli along the span, and in the other two directions, three ratios of Poisson, and three
    shear moduli."""
    along, across, shear = material
    return [
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS",
        f"{along:.6g},{across:.6g},{across:.6g},0.05,0.05,0.05,{shear:.6g},{shear:.6g},",
        f"{shear:.6g},293",
    ]


def step(kind: str, forces: dict[int, float], output: list[str], axis: int = 3) -> list[str]:
    loads = [f"{node},{axis},{force:.9g}" for node, force in forces.items()]
    return ["*STEP", kind, "*CLOAD,OP=NEW", *loads, *output, "*END STEP"]


def run(lines: list[str]) -> str:
    """The results that CalculiX prints for a model."""
    command = shlex.split(os.environ.get("CALCULIX", "ccx"))
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:
        (Path(folder) / "wing.inp").write_text("\n".join([*lines, ""]))
        # CalculiX gave wrong answers with many threads.
        one_thread = os.environ | {"OMP_NUM_THREADS": "1"}
        try:
            done = subprocess.run(
                [*command, "wing"], cwd=folder, env=one_thread, capture_output=True, text=True
            )
        except FileNotFoundError:
            raise RuntimeError(
                f"there is no program `{command[0]}`. Install CalculiX from "
                "https://www.calculix.de, and put the command that starts it in the environment "
                "variable CALCULIX if it is not `ccx`"
            ) from None
        results = Path(folder) / "wing.dat"
        if done.returncode or "*ERROR" in done.stdout or not results.exists():
            raise RuntimeError(f"CalculiX stopped: {(done.stdout + done.stderr)[-2000:]}")
        return results.read_text()


def blocks(text: str) -> list[tuple[str, list[list[str]]]]:
    """Each table in the results, with its title."""
    blocks: list[tuple[str, list[list[str]]]] = []
    for line in text.splitlines():
        words = line.split()
        if words and words[0].isdigit():
            blocks[-1][1].append(words)
        elif words:
            blocks.append((line.strip(), []))
    return blocks
