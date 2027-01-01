"""A finite element mesh of one half of a wing that mainspar has sized.

The skin, the web, and the spar caps are shells, and the foam core is solid. A wing with ribs
has them as shells. x points aft, y to the tip, and z up, in SI units.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from itertools import product
from typing import Any, NamedTuple

from .. import _native

M: dict[str, float] = json.loads(_native.properties())
"""The numbers in `data/materials.toml`, by names such as `balsa.modulus`."""
DEPTH_RATIO = 0.85
"""Between the caps, divided by the airfoil thickness, as in `src/structure/style.rs`."""
CAP_HEIGHT = 0.05
"""Of the strip of web that stands for a spar cap, divided by the airfoil thickness."""
ROWS, CAP_ROWS = 6, (1, 4)
"""Elements from the lower skin to the upper one. The caps fill the second and the fifth."""


class Material(NamedTuple):
    """Stiffness along the span, across it, and in shear."""

    along: float
    across: float
    shear: float


BALSA = Material(M["balsa.modulus"], M["balsa.modulus"], M["balsa.shear_modulus"])
SHEETING = Material(BALSA.along / 100, BALSA.across, BALSA.shear)
"""Balsa skin buckles early, so it carries no bending here, as in mainspar."""
WOOD_WEB = Material(BALSA.along / 30, BALSA.along, BALSA.shear)
"""Its grain is upright. Across the grain, balsa has a few percent of its stiffness."""
CLOTH = Material(
    M["carbon_laminate.modulus"], M["carbon_laminate.modulus"], M["carbon_laminate.shear_modulus"]
)
SKIN_STRENGTH = M["carbon_laminate.strength"]
CLOTH_45 = Material(14e9, 14e9, M["carbon_laminate.shear_modulus_45"])
"""Cloth with its fibres at 45 degrees, stretched between them. Its stiffness follows from that of
the cloth."""
CAPS = Material(M["carbon_caps.modulus"], 8e9, 4e9)
SPRUCE = Material(M["spruce.modulus"], 0.5e9, 0.6e9)
FOAM = Material(M["foam.modulus"], M["foam.modulus"], M["foam.shear_modulus"])
CORE = Material(0.1e9, 0.1e9, 0.05e9)
"""Balsa across its grain, between two faces of cloth. An assumption. It holds the faces apart, and
adds next to no stiffness of its own."""


class Layer(NamedTuple):
    material: Material
    thickness: float


@dataclass(frozen=True)
class Style:
    skin: Material
    web: Material
    caps: Material
    cap_strength: float
    web_place: float
    """Fraction of the chord. `Wing.of` puts the web of a shell where its airfoil is thickest."""
    closed: bool = False
    """The skin goes all the way around the airfoil. Otherwise it ends at the web."""
    skin_core: float = 0.0
    """Thickness of the core between two halves of the skin."""
    web_core: float = 0.0


STYLES = {
    "shell": Style(CLOTH, CLOTH_45, CAPS, M["carbon_caps.strength"], 0.30, closed=True),
    "carbon-spar-ribs": Style(
        CLOTH,
        CLOTH_45,
        CAPS,
        M["carbon_caps.strength"],
        M["practice.nose_box_coverage"],
        skin_core=M["practice.nose_box_core"],
        web_core=M["practice.web_core"],
    ),
    "wood-ribs": Style(
        SHEETING, WOOD_WEB, SPRUCE, M["spruce.strength"], M["practice.wood_sheeting_coverage"]
    ),
}


@dataclass(frozen=True)
class Wing:
    """A straight tapered wing."""

    style: Style
    half_span: float
    root_chord: float
    tip_chord: float
    airfoil: str
    """As the native module takes it."""
    camber: float
    thickness: float
    """Of the airfoil. Both are divided by the chord."""
    skin: float
    """Thickness of all its layers together."""
    spar: tuple[Any, ...]
    """The sections of `wing_flex.spar`, at equal steps from the root to the tip."""

    @classmethod
    def of(cls, study: Any, aircraft: Any) -> Wing:
        """The wing of an :class:`~mainspar.Aircraft` that a :class:`~mainspar.Study` gave."""
        wing, style = aircraft.design.wing, STYLES[study.style.wing]
        airfoil = json.dumps(study.airfoil and study.airfoil._input())
        thickness = wing.surface.thickness_ratio
        if style.closed:
            places = [place / 100 for place in range(1, 100)]
            sides = _native.sides(airfoil, wing.camber, thickness, places)
            _, thickest = max((up - low, place) for place, (up, low) in zip(places, sides))
            style = replace(style, web_place=thickest)
        return cls(
            style=style,
            half_span=wing.surface.span / 2,
            root_chord=wing.surface.root_chord,
            tip_chord=wing.surface.tip_chord,
            airfoil=airfoil,
            camber=wing.camber,
            thickness=thickness,
            skin=wing.skin,
            spar=tuple(aircraft.wing_flex.spar),
        )

    def chord(self, y: float) -> float:
        """`y` is a share of the half span."""
        return self.root_chord + (self.tip_chord - self.root_chord) * y

    def sides(self, places: Sequence[float]) -> list[list[float]]:
        """Heights of the upper and the lower side at fractions of a chord of one."""
        return _native.sides(self.airfoil, self.camber, self.thickness, places)

    def spar_at(self, name: str, y: float) -> float:
        """A number of the spar, between two of its sections."""
        place = y * (len(self.spar) - 1)
        low = min(int(place), len(self.spar) - 2)
        inner, outer = (self.spar[low + step][name] for step in (0, 1))
        return inner + (outer - inner) * (place - low)

    def lift_strips(self, lift: float, strips: int) -> list[float]:
        """Lift of each strip of one half by the method of Schrenk, for the `lift` of both."""

        def ellipse(y: float) -> float:
            return (y * math.sqrt(1 - y * y) + math.asin(y)) * 2 / math.pi

        edges = [strip / strips for strip in range(strips + 1)]
        mean_chord = (self.root_chord + self.tip_chord) / 2
        return [
            lift / 4 * (self.chord((a + b) / 2) / mean_chord * (b - a) + ellipse(b) - ellipse(a))
            for a, b in zip(edges, edges[1:])
        ]


class Fineness(NamedTuple):
    """How many elements lie along each part of a wing."""

    span: int = 20
    """Along the half span of a wing without ribs."""
    bay: int = 2
    """From one rib to the next."""
    front: int = 6
    """Along the chord in front of the web."""
    rear: int = 12
    """Along the chord behind the web of a closed skin."""


class Element(NamedTuple):
    kind: str
    layers: tuple[Layer, ...]
    """They lie on each other in a shell."""
    nodes: list[int]
    part: str
    y: float
    """Share of the half span, in the middle of the element."""


class Mesh:
    """Elements of second order on a grid of `(i, j, k)`: aft, to the tip, and up. The corners of
    the elements have even numbers, and the nodes between them one odd number."""

    def __init__(self, wing: Wing, fineness: Fineness = Fineness()):
        self.wing, style = wing, wing.style
        self.ribs = 0 if style.closed else max(1, round(wing.half_span / M["practice.rib_spacing"]))
        self.span = fineness.span if style.closed else self.ribs * fineness.bay
        self.web = 2 * fineness.front
        self.last = self.web + (2 * fineness.rear if style.closed else 0)
        self.numbers: dict[tuple[int, int, int], int] = {}
        self.places: list[tuple[float, float, float]] = []
        self.elements: list[Element] = []
        self.columns = [self._column(i) for i in range(self.last + 1)]
        self.sides = wing.sides(self.columns)
        high, low = self.sides[self.web]
        # From the middle of the web to its edges, which are at -1 and 1.
        half = (high - low) / 2 / wing.thickness
        cap, height = DEPTH_RATIO / 2 / half, CAP_HEIGHT / 2 / half
        edges = [cap - height, cap + height]
        self.levels = [-1.0, -edges[1], -edges[0], 0.0, *edges, 1.0]
        self._fill()

    def node(self, i: int, j: int, k: int = ROWS) -> int:
        """The upper and the lower skin meet at the nose, and at the trailing edge."""
        if i == 0 or (self.wing.style.closed and i == self.last):
            k = ROWS
        if (i, j, k) not in self.numbers:
            self.places.append(self._place(i, j, k))
            self.numbers[i, j, k] = len(self.places)
        return self.numbers[i, j, k]

    def root(self) -> list[int]:
        return [number for (_, j, _), number in self.numbers.items() if j == 0]

    def _column(self, i: int) -> float:
        """As a fraction of the chord."""
        web = self.wing.style.web_place
        if i <= self.web:
            # Short elements at the nose, where the airfoil bends most.
            return web * (i / self.web) ** 2
        return web + (1 - web) * (i - self.web) / (self.last - self.web)

    def _place(self, i: int, j: int, k: int) -> tuple[float, float, float]:
        level = (self.levels[k // 2] + self.levels[(k + 1) // 2]) / 2
        high, low = self.sides[i]
        y = j / (2 * self.span)
        chord = self.wing.chord(y)
        z = (high + low) / 2 + level * (high - low) / 2
        # The quarter chord is straight.
        return (self.columns[i] - 0.25) * chord, y * self.wing.half_span, z * chord

    def _shell(self, part, layers, corner, first, second) -> None:
        """A shell element from a corner along two directions of the grid."""
        ring = [(0, 0), (2, 0), (2, 2), (0, 2), (1, 0), (2, 1), (1, 2), (0, 1)]
        nodes = [
            self.node(*(c + a * f + b * s for c, f, s in zip(corner, first, second)))
            for a, b in ring
        ]
        self._add("S8R", layers, nodes, part, corner[1])

    def _solid(self, i: int, j: int, k: int) -> None:
        ring = [(0, 0), (2, 0), (2, 2), (0, 2)]
        sides = [(1, 0), (2, 1), (1, 2), (0, 1)]
        places = [(a, b, c) for c in (0, 2) for a, b in ring]
        places += [(a, b, c) for c in (0, 2) for a, b in sides]
        places += [(a, b, 1) for a, b in ring]
        nodes = [self.node(i + a, j + b, k + c) for a, b, c in places]
        self._add("C3D20R", (Layer(FOAM, 0.0),), nodes, "foam", j)

    def _add(self, kind, layers, nodes, part, j) -> None:
        self.elements.append(Element(kind, layers, nodes, part, (j + 1) / (2 * self.span)))

    def _fill(self) -> None:
        wing, style = self.wing, self.wing.style
        aft, out, up = (1, 0, 0), (0, 1, 0), (0, 0, 1)
        cells = range(0, self.last, 2)
        # Where the upper and the lower skin meet, there is no room for foam or a rib.
        filled = [i for i in cells if i > 0 and not (style.closed and i == self.last - 2)]
        rows = range(0, 2 * ROWS, 2)
        skin = _faces(style.skin, wing.skin, style.skin_core)
        cap_height = CAP_HEIGHT * wing.thickness
        for strip in range(self.span):
            j, y = 2 * strip, (strip + 0.5) / self.span
            for i in cells:
                self._shell("lower skin", skin, (i, j, 0), aft, out)
                self._shell("upper skin", skin, (i, j, 2 * ROWS), aft, out)
            cap = (Layer(style.caps, wing.spar_at("cap_area", y) / (cap_height * wing.chord(y))),)
            web = _faces(style.web, wing.spar_at("web_thickness", y), style.web_core)
            for row, k in enumerate(rows):
                part = {CAP_ROWS[0]: "lower cap", CAP_ROWS[1]: "upper cap"}.get(row, "web")
                self._shell(part, web if part == "web" else cap, (self.web, j, k), out, up)
            if style.closed:
                for i, k in product(filled, rows):
                    self._solid(i, j, k)
        rib = (Layer(BALSA, M["practice.rib_thickness"]),)
        for number, i, k in product(range(1, self.ribs + 1), filled, rows):
            self._shell("rib", rib, (i, 2 * self.span * number // self.ribs, k), aft, up)


def _faces(material: Material, thickness: float, core: float) -> tuple[Layer, ...]:
    """One layer, or two halves of it with a core between them."""
    if not core:
        return (Layer(material, thickness),)
    face = Layer(material, thickness / 2)
    return face, Layer(CORE, core), face
