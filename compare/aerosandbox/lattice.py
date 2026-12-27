"""Lift, induced drag, and moment of the wing and tail, from a vortex lattice.

AeroSandbox has a lattice of its own. It places its panels up to the wing tip, takes the
slope of a panel at its nodes, and returns no forces by strip. This one uses the same
horseshoe vortex of AeroSandbox on the panels of mainspar.
"""

from dataclasses import dataclass
from typing import Any

import aerosandbox.numpy as np
from aerosandbox.aerodynamics.aero_3D.singularities.uniform_strength_horseshoe_singularities import (
    calculate_induced_velocity_horseshoe,
)

# It only keeps a vortex from acting on itself.
CORE_RADIUS = 1e-7


def strip_edge(j, strips):
    """The strips stop a quarter of a strip before the tip."""
    return j / (strips + 0.25)


@dataclass
class Sheet:
    """Nodes of the right half, as `nodes[chordwise][spanwise]`."""

    nodes: list
    chords: list
    areas: list
    dihedral: Any


def sheet(surface, grid, quarter_chord, height, slope, dihedral=0.0):
    """`slope(span, x)` is how steeply the surface rises towards the rear.

    `dihedral` is how far each half rises towards its tip, in radians.
    """
    chordwise, spanwise = grid
    panel = 1 / chordwise
    edges = []
    for j in range(spanwise + 1):
        span = strip_edge(j, spanwise)
        chord = surface.chord_at(span)
        slopes = [slope(span, (i + 0.75) * panel) for i in range(chordwise)]

        def rise(x):
            return sum(s * min(max(x - i * panel, 0), panel) for i, s in enumerate(slopes))

        edges.append(
            [
                (
                    quarter_chord + chord * (i * panel - 0.25),
                    surface.span * span / 2 * np.cos(dihedral),
                    height
                    + surface.span * span / 2 * np.sin(dihedral)
                    + chord * (rise(i * panel) - rise(0.25)),
                )
                for i in range(chordwise + 1)
            ]
        )
    chords = [
        (surface.chord_at(strip_edge(j, spanwise)) + surface.chord_at(strip_edge(j + 1, spanwise)))
        / 2
        for j in range(spanwise)
    ]
    # The last strip also stands for the quarter strip beyond the mesh.
    widths = [1.0] * (spanwise - 1) + [1.25]
    areas = [
        chord * surface.span * strip_edge(1, spanwise) / 2 * width
        for chord, width in zip(chords, widths)
    ]
    return Sheet([list(row) for row in zip(*edges)], chords, areas, dihedral)


def _mix(*terms):
    return [sum(weight * node[axis] for weight, node in terms) for axis in range(3)]


def _cross(a, b):
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def _columns(points):
    return [np.array([point[axis] for point in points]) for axis in range(3)]


@dataclass
class Loads:
    """Divided by dynamic pressure. Totals are for both halves."""

    lift: Any
    drag: Any
    moment: Any
    """Nose-up about the nose."""
    strip_lift: Any
    """Lift coefficient of each strip on the right half."""


class Lattice:
    def __init__(self, sheets):
        left, right, control, normal, areas = [], [], [], [], []
        self.strips, dihedral = [], []
        for part in sheets:
            for j in range(len(part.nodes[0]) - 1):
                first = len(left)
                for front, rear in zip(part.nodes, part.nodes[1:]):
                    n00, n01, n10, n11 = front[j], front[j + 1], rear[j], rear[j + 1]
                    left.append(_mix((0.75, n00), (0.25, n10)))
                    right.append(_mix((0.75, n01), (0.25, n11)))
                    control.append(_mix((0.125, n00), (0.375, n10), (0.125, n01), (0.375, n11)))
                    cross = _cross(_mix((1, n10), (-1, n01)), _mix((1, n11), (-1, n00)))
                    length = sum(c**2 for c in cross) ** 0.5
                    normal.append([c / length for c in cross])
                self.strips.append((first, len(left)))
            areas += part.areas
            dihedral += [part.dihedral] * len(part.areas)
        self.areas, self.dihedral = np.array(areas), np.array(dihedral)
        self.left, self.right = _columns(left), _columns(right)
        self.centre = [(a + b) / 2 for a, b in zip(self.left, self.right)]
        self.bound = [b - a for a, b in zip(self.left, self.right)]
        normal = _columns(normal)
        matrix = sum(
            velocity * np.reshape(n, (-1, 1))
            for velocity, n in zip(self._velocities(_columns(control)), normal)
        )
        # The strengths for air that moves along x, and for air that moves along z.
        self.strengths = [np.linalg.solve(matrix, -normal[axis]) for axis in (0, 2)]
        self.induced = self._velocities(self.centre)

    def _velocities(self, points):
        """At each point, from a unit strength of each panel and its mirror image."""

        def tall(x):
            return np.reshape(x, (-1, 1))

        def wide(x):
            return np.reshape(x, (1, -1))

        mirror = (1, -1, 1)
        ends = [
            (self.left, self.right),
            (
                [sign * x for sign, x in zip(mirror, self.right)],
                [sign * x for sign, x in zip(mirror, self.left)],
            ),
        ]
        halves = [
            calculate_induced_velocity_horseshoe(
                *map(tall, points),
                *map(wide, left),
                *map(wide, right),
                vortex_core_radius=CORE_RADIUS,
            )
            for left, right in ends
        ]
        return [a + b for a, b in zip(*halves)]

    def loads(self, angle):
        """`angle` is in radians."""
        sin, cos = np.sin(angle), np.cos(angle)
        strength = cos * self.strengths[0] + sin * self.strengths[1]
        onset = (cos, 0, sin)
        velocity = [v @ strength + u for v, u in zip(self.induced, onset)]
        force = [2 * strength * f for f in _cross(velocity, self.bound)]
        up = force[2] * cos - force[0] * sin
        along = force[0] * cos + force[2] * sin
        # The lift of a strip is across its own span.
        lift, side = (np.array([np.sum(f[a:b]) for a, b in self.strips]) for f in (up, force[1]))
        strip_lift = lift * np.cos(self.dihedral) - side * cos * np.sin(self.dihedral)
        return Loads(
            lift=2 * np.sum(up),
            drag=2 * np.sum(along),
            moment=2 * np.sum(self.centre[2] * force[0] - self.centre[0] * force[2]),
            strip_lift=strip_lift / self.areas,
        )
