"""Compares the drag of round bodies in SU2 with that in a wind tunnel.

NACA Technical Note 614, table II and figure 5, for six bodies 40 inches long. The drag is
divided by frontal area. NACA Report 540, table II, for a round fuselage and a rectangular one
with the same section area.
"""

import argparse
import math
from concurrent.futures import ThreadPoolExecutor

from mainspar.checks._su2 import drag_area

NOSE = [1.25, 2.5, 5, 10, 20, 30]
TAIL = [50, 60, 70, 80, 85, 90, 95, 97.5, 100]
"""Stations in percent of the length."""
# How far the nose lies in front of station 0, the station of the greatest radius, and the radii.
FORMS = {
    "111": (
        (0.18, 38.83, None, [2.075, 3.135, 4.700, 6.725, 8.880, 9.800]),
        [9.700, 8.875, 7.350, 5.145, 3.930, 2.655, 1.340, 0.675, 0],
    ),
    "221": (
        (1.17, 41.05, 2.725, [3.890, 4.745, 6.025, 7.695, 9.365, 9.885]),
        [9.930, 9.540, 8.485, 6.450, 5.035, 3.460, 1.800, 0.920, 0],
    ),
    "222": (
        (1.17, 40.02, 2.735, [3.900, 4.755, 6.035, 7.700, 9.370, 9.900]),
        [9.895, 9.500, 8.690, 7.335, 6.345, 5.005, 3.035, 1.700, 0],
    ),
    "332": (
        (1.89, 42.00, 3.825, [4.865, 5.670, 6.865, 8.375, 9.620, 9.925]),
        [9.970, 9.760, 9.170, 7.985, 7.070, 5.800, 3.895, 2.455, 0],
    ),
}
# Reynolds number in millions, and the drag that was measured there. Two models had the nose of
# one form and the tail of another.
MEASURED = {
    "111": ("111", "111", {1.4: 0.0566, 5.3: 0.056, 25: 0.046}),
    "121": ("111", "221", {1.4: 0.0610}),
    "211": ("222", "111", {1.4: 0.0637}),
    "221": ("221", "221", {1.4: 0.0673}),
    "222": ("222", "222", {1.4: 0.0711}),
    "332": ("332", "332", {1.4: 0.0767, 5.3: 0.070, 25: 0.058}),
}
FUSELAGE = [
    *[(-0.156, 0.0), (0.0, 0.772), (0.25, 1.242), (0.5, 1.572), (1.0, 2.044), (2.0, 2.650)],
    *[(4.0, 3.238), (6.0, 3.410), (8.0, 3.440), (10.0, 3.406), (12.0, 3.268), (14.0, 2.990)],
    *[(16.0, 2.516), (17.0, 2.170), (18.0, 1.698), (19.0, 1.0), (19.5, 0.548), (20.0, 0.0)],
]
"""Station and diameter of the round fuselage, in inches."""


def form(nose, tail):
    """Stations and radii, with the nose of one form and the tail of another."""
    (front, widest, first, radii), _ = FORMS[nose]
    (_, own_widest, _, _), rear = FORMS[tail]
    points = [(-front, 0.0), *([(0.0, first)] if first else []), *zip(NOSE, radii)]
    points += [(widest, 10.0), *((widest + x - own_widest, r) for x, r in zip(TAIL, rear))]
    return [(x / 100, r / 100) for x, r in points]


def smooth(points, pieces=600):
    """A curve through points on a body. The square of its radius is a cubic spline, which gives
    it a round nose."""
    xs, ys = [x for x, _ in points], [r * r for _, r in points]
    steps = [b - a for a, b in zip(xs, xs[1:])]
    slopes = [(b - a) / step for a, b, step in zip(ys, ys[1:], steps)]
    # The bend at each point, from the usual three-band equations, without bend at both ends.
    bends, factors = [0.0] * len(xs), [(0.0, 0.0)]
    for i in range(1, len(xs) - 1):
        ratio, right = factors[-1]
        pivot = 2 * (steps[i - 1] + steps[i]) - steps[i - 1] * ratio
        value = (6 * (slopes[i] - slopes[i - 1]) - steps[i - 1] * right) / pivot
        factors.append((steps[i] / pivot, value))
    for i in range(len(xs) - 2, 0, -1):
        ratio, right = factors[i]
        bends[i] = right - ratio * bends[i + 1]
    curve = []
    for piece in range(pieces + 1):
        x = xs[0] + (xs[-1] - xs[0]) * (1 - math.cos(math.pi * piece / pieces)) / 2
        i = max(k for k in range(len(steps)) if xs[k] <= x)
        a, b, h = xs[i + 1] - x, x - xs[i], steps[i]
        square = (bends[i] * a**3 + bends[i + 1] * b**3) / (6 * h)
        square += (ys[i] / h - bends[i] * h / 6) * a + (ys[i + 1] / h - bends[i + 1] * h / 6) * b
        curve.append((x, math.sqrt(max(0.0, square))))
    curve[0], curve[-1] = (xs[0], 0.0), (xs[-1], 0.0)
    return curve


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=6)
    options = parser.parse_args()
    cases = [
        (f"{name} at {reynolds} million", form(nose, tail), reynolds * 1e6, drag * math.pi * 0.01)
        for name, (nose, tail, measured) in MEASURED.items()
        for reynolds, drag in measured.items()
    ]
    length = 20.156
    fuselage = [(x / length, d / 2 / length) for x, d in FUSELAGE]
    reynolds = 3.1e6 * length / 5
    cases.append(("round fuselage", fuselage, reynolds, 0.0041 * 150 / length**2))
    # The round body stands for the rectangular one, and the drag grows with the perimeter.
    box = 0.0049 * 150 / length**2 * (math.pi * 3.44) / (2 * (3.44 + 2.702))
    cases.append(("rectangular fuselage", fuselage, reynolds, box))
    with ThreadPoolExecutor(options.workers) as pool:
        found = pool.map(lambda case: drag_area(smooth(case[1]), case[2]), cases)
        for (name, _, _, measured), drag in zip(cases, found):
            print(f"{name:24}{drag / measured - 1:+8.1%}", flush=True)


if __name__ == "__main__":
    main()
