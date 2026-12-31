"""Three problems with a known answer, which show that the models of `mainspar.checks` are right.

A tube bends, a flat plate buckles, and a curved plate buckles. All of them are sheets of 0/90
material without a favourite direction, made from the same elements as a wing.
"""

import math

from mainspar.checks._calculix import blocks, first_factor, model, run, step
from mainspar.checks._wing import Element, Layer, Material

MODULUS, POISSON = 50e9, 0.05
SHEET = Material(MODULUS, MODULUS, MODULUS / (2 * (1 + POISSON)))


def sheet(across, along, place, thickness, closed=False):
    """Shell elements on a grid, and the number of each node. `place` takes two shares."""
    numbers, places, elements = {}, [], []

    def node(i, j):
        i = i % (2 * across) if closed else i
        if (i, j) not in numbers:
            places.append(place(i / (2 * across), j / (2 * along)))
            numbers[i, j] = len(places)
        return numbers[i, j]

    ring = [(0, 0), (2, 0), (2, 2), (0, 2), (1, 0), (2, 1), (1, 2), (0, 1)]
    for i in range(0, 2 * across, 2):
        for j in range(0, 2 * along, 2):
            nodes = [node(i + a, j + b) for a, b in ring]
            y = (j + 1) / (2 * along)
            elements.append(Element("S8R", (Layer(SHEET, thickness),), nodes, str(i), y))
    return places, elements, numbers


def edge(numbers, j, last, force, closed=False):
    """A force, spread evenly over the edge at `j`."""
    forces = {}
    for i in range(0, last, 2):
        for own, share in enumerate((1 / 6, 4 / 6, 1 / 6)):
            node = numbers[(i + own) % last if closed else i + own, j]
            forces[node] = forces.get(node, 0.0) + force * share * 2 / last
    return forces


def tube():
    """Strain in the middle of a clamped tube with a force on its end, from the beam formula."""
    radius, length, thickness, force, across, along = 0.03, 0.9, 0.0005, 50.0, 24, 30

    def place(around, y):
        angle = 2 * math.pi * around
        return radius * math.sin(angle), y * length, radius * math.cos(angle)

    places, elements, numbers = sheet(across, along, place, thickness, closed=True)
    end = edge(numbers, 2 * along, 2 * across, force, closed=True)
    middle = [n for n, own in enumerate(elements, 1) if own.part == "0" and 0.49 < own.y < 0.53]
    text = model(places, elements) + ["*ELSET,ELSET=MIDDLE", *map(str, middle), "*BOUNDARY"]
    text += [f"{node},1,6" for (_, j), node in numbers.items() if j == 0]
    text += step("*STATIC", end, ["*EL PRINT,ELSET=MIDDLE", "E"])
    rows = next(rows for title, rows in blocks(run(text)) if title.startswith("strains"))
    strain = sum(float(row[2]) for row in rows) / len(rows)
    element = elements[middle[0] - 1]
    height = radius * math.cos(math.pi / across)
    stiffness = MODULUS * math.pi * radius**3 * thickness
    return abs(strain), force * length * (1 - element.y) * height / stiffness


def plate(radius=None):
    """Stress at which a long plate buckles when its ends are pushed together, with edges that
    turn freely. Flat, or curved to a part of a cylinder. Timoshenko and Gere, Theory of Elastic
    Stability, for a plate of four half waves or more, and for a whole cylinder."""
    width, length, thickness, across, along = 0.1, 0.4, 0.001, 14, 56

    def place(x, y):
        if radius is None:
            return (x - 0.5) * width, y * length, 0.0
        angle = (x - 0.5) * width / radius
        return radius * math.sin(angle), y * length, radius * math.cos(angle)

    places, elements, numbers = sheet(across, along, place, thickness)
    held = [n for (i, j), n in numbers.items() if i in (0, 2 * across) or j in (0, 2 * along)]
    text = [*model(places, elements), "*NSET,NSET=EDGES", *map(str, held)]
    if radius is None:
        axis = 2
        text += [
            "*BOUNDARY",
            "EDGES,3",
            f"{numbers[across, 0]},1",
            f"{numbers[across, 2 * along]},1",
        ]
    else:
        # Out of the plate, across it, and along it. With edges that slide sideways, it would
        # buckle at about half of the stress.
        axis = 3
        text += ["*TRANSFORM,NSET=EDGES,TYPE=C", "0,0,0,0,1,0", "*BOUNDARY", "EDGES,1,2"]
    text += [f"{numbers[0, along]},{axis}", f"{numbers[2 * across, along]},{axis}"]
    push = edge(numbers, 0, 2 * across, width * thickness)
    push |= edge(numbers, 2 * along, 2 * across, -width * thickness)
    found = first_factor(text + step("*BUCKLE\n4", push, [], axis))
    if radius is None:
        known = 4 * math.pi**2 * MODULUS * (thickness / width) ** 2 / (12 * (1 - POISSON**2))
    else:
        known = MODULUS * thickness / (radius * math.sqrt(3 * (1 - POISSON**2)))
    return found, known


if __name__ == "__main__":
    problems = {
        "strain of a tube that bends": tube,
        "buckling stress of a flat plate": plate,
        "buckling stress of a curved plate": lambda: plate(0.1),
    }
    for name, solve in problems.items():
        found, known = solve()
        print(f"{name:36}{found:12.4g}{known:12.4g}{found / known - 1:+8.1%}")
