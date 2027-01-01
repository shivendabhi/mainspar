"""The outside of a round body, and a mesh of the air around it.

Lengths are divided by the length of the body. x points aft from its nose.
"""

import math
from bisect import bisect_right
from itertools import accumulate, pairwise
from typing import Any

Point = tuple[float, float]
"""x, and the distance from the axis."""

ROUNDING = 0.5
"""Radius of the edge between a taper and the straight part, divided by that of the body. At a
sharp edge the air leaves the nose, and the body has several times the drag."""
ARC = 24
"""Pieces of an arc."""
AROUND, OUTWARDS = 220, 90
"""Elements along the body, and from the body to the end of the air."""
FAR = 12.0
"""Distance from the body to the end of the air."""
WALL = 8.4
"""Height of the first element, times the Reynolds number. It has to lie in the thinnest layer
of the air, next to the wall."""
BLEND = 0.6
"""Distance from the body where the mesh turns from its shape to a circle."""


def outline(body: Any, radius: float) -> list[Point]:
    """Points on a round body with the tapers of the body of an :class:`~mainspar.Aircraft`.

    `radius` is that of the straight part. Its edges are rounded, and its ends are closed with
    parts of a sphere."""
    nose, cone = body.nose.length / body.length, body.cone.length / body.length
    front, rear = radius * body.nose.end, radius * body.cone.end
    ends = (0.0, front), (1.0, rear)
    edges = (nose, radius), (1.0 - cone, radius)
    front_cap = _cap(front, math.atan2(radius - front, nose))
    rear_cap = _cap(rear, math.atan2(radius - rear, cone))
    return [
        *((-x, r) for x, r in reversed(front_cap)),
        *_rounded(ends[0], edges[0], edges[1], ROUNDING * radius),
        *_rounded(edges[0], edges[1], ends[1], ROUNDING * radius),
        *((1.0 + x, r) for x, r in rear_cap),
    ]


def _cap(edge: float, slope: float) -> list[Point]:
    """Part of a sphere that goes on from a cone with this slope, down to the axis."""
    radius = edge / math.cos(slope)
    angles = [slope + (math.pi / 2 - slope) * step / ARC for step in range(ARC + 1)]
    points = [(radius * (math.sin(a) - math.sin(slope)), radius * math.cos(a)) for a in angles]
    return [*points[:-1], (points[-1][0], 0.0)]


def _rounded(before: Point, edge: Point, after: Point, radius: float) -> list[Point]:
    """An arc in place of an edge. It is smaller where the sides are too short for it."""
    into = math.atan2(edge[1] - before[1], edge[0] - before[0])
    out = math.atan2(after[1] - edge[1], after[0] - edge[0])
    half = abs(out - into) / 2
    if half < 1e-6:
        return [edge]
    room = 0.45 * min(math.dist(before, edge), math.dist(edge, after))
    radius = min(radius, room / math.tan(half))
    cut = radius * math.tan(half)
    x = edge[0] - cut * math.cos(into) + radius * math.sin(into)
    r = edge[1] - cut * math.sin(into) - radius * math.cos(into)
    angles = [into + (out - into) * step / ARC for step in range(ARC + 1)]
    return [(x - radius * math.sin(a), r + radius * math.cos(a)) for a in angles]


def mesh(outside: list[Point], reynolds: float) -> str:
    """The air around a body as a file for SU2, with the markers `body`, `far`, and `axis`.

    Half of a section is enough for a flow that is the same all around the axis."""
    wall = _spread(outside)
    normals = _normals(wall)
    middle = (wall[0][0] + wall[-1][0]) / 2
    points: list[Point] = []
    for height in _heights(WALL / reynolds):
        far = (height / BLEND) ** 1.5
        round_ = min(1.0, far / (1 + far) * (1 + (BLEND / FAR) ** 1.5))
        shrink = 1 - height / FAR
        for i, ((x, r), normal) in enumerate(zip(wall, normals)):
            angle = math.pi * (1 - i / AROUND)
            near = x + height * math.cos(normal), r + height * math.sin(normal)
            circle = (
                middle + (x - middle) * shrink + height * math.cos(angle),
                r * shrink + height * math.sin(angle),
            )
            points.append(
                (
                    near[0] + (circle[0] - near[0]) * round_,
                    0.0 if i in (0, AROUND) else near[1] + (circle[1] - near[1]) * round_,
                )
            )
    row = AROUND + 1
    corners = [(i, i + 1, i + row + 1, i + row) for i in range(OUTWARDS * row) if i % row < AROUND]
    if not all(_turns_left([points[corner] for corner in own]) for own in corners):
        raise RuntimeError("the mesh around the body folds over itself")
    last = OUTWARDS * row
    markers = {
        "body": [(i, i + 1) for i in range(AROUND)],
        "far": [(last + i, last + i + 1) for i in range(AROUND)],
        "axis": [(j * row + i, (j + 1) * row + i) for i in (0, AROUND) for j in range(OUTWARDS)],
    }
    lines = ["NDIME= 2", f"NELEM= {len(corners)}"]
    lines += ["9 " + " ".join(map(str, own)) for own in corners]
    lines += [f"NPOIN= {len(points)}", *(f"{x:.12g} {r:.12g}" for x, r in points)]
    lines.append(f"NMARK= {len(markers)}")
    for name, sides in markers.items():
        lines += [f"MARKER_TAG= {name}", f"MARKER_ELEMS= {len(sides)}"]
        lines += [f"3 {a} {b}" for a, b in sides]
    return "\n".join([*lines, ""])


def _spread(outside: list[Point]) -> list[Point]:
    """Points at the corners of the elements. They lie closer where the body bends, and at its
    ends."""
    lengths = [math.dist(a, b) for a, b in pairwise(outside)]
    slopes = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in pairwise(outside)]
    turns = [abs(b - a) for a, b in pairwise(slopes)]
    turns = [(a + b) / 2 for a, b in pairwise([math.pi, *turns, math.pi])]
    whole, bend = sum(lengths), sum(turns)
    weights = [0.6 * a / whole + 0.4 * b / bend for a, b in zip(lengths, turns)]
    places = [0.0, *accumulate(weights)]
    spread = []
    for i in range(AROUND + 1):
        # Closer to each other at both ends.
        share = i / AROUND
        share = 0.5 * share + 0.25 * (1 - math.cos(math.pi * share))
        piece = min(bisect_right(places, share) - 1, len(weights) - 1)
        part = (share - places[piece]) / weights[piece]
        (x, r), (next_x, next_r) = outside[piece : piece + 2]
        spread.append((x + (next_x - x) * part, r + (next_r - r) * part))
    return spread


def _normals(wall: list[Point]) -> list[float]:
    """Directions away from the body as angles, which change slowly from one to the next."""
    inside = [math.atan2(c[0] - a[0], -(c[1] - a[1])) for a, c in zip(wall, wall[2:])]
    angles = [math.pi, *inside, 0.0]
    for _ in range(60):
        between = [(a + 2 * b + c) / 4 for a, b, c in zip(angles, angles[1:], angles[2:])]
        angles = [math.pi, *between, 0.0]
    return angles


def _heights(first: float) -> list[float]:
    """Of the corners above the body. Every element is higher than the last by the same ratio."""

    def height(ratio: float, row: int) -> float:
        return first * (ratio**row - 1) / (ratio - 1)

    low, high = 1.001, 2.0
    for _ in range(60):
        ratio = (low + high) / 2
        low, high = (ratio, high) if height(ratio, OUTWARDS) < FAR else (low, ratio)
    return [height(low, row) for row in range(OUTWARDS + 1)]


def _turns_left(corners: list[Point]) -> bool:
    """Whether the corners go around their middle against the clock, at each of them."""
    a, b, c, d = corners
    across, up = (c[0] - a[0], c[1] - a[1]), (d[0] - b[0], d[1] - b[1])
    return across[0] * up[1] - across[1] * up[0] > 0
