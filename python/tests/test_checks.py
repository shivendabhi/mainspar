"""The model of a wing that goes to CalculiX. Tests that solve it need CalculiX."""

import math
import os
import shlex
import shutil
import unittest
from collections import defaultdict
from dataclasses import replace
from unittest import mock

from test_study import PLAIN, STUDY

from mainspar import Airfoil, Style, checks
from mainspar.checks._wing import Fineness, Mesh, Wing

CALCULIX = shlex.split(os.environ.get("CALCULIX", "ccx"))[0]


def study(wing):
    body = "shell" if wing == "shell" else "wood-frame"
    return replace(STUDY, style=Style(wing=wing, tail="film", body=body, landing_gear=False))


def areas(mesh):
    """Of each part of the mesh, from the corners of its shells."""
    found = defaultdict(float)
    for element in mesh.elements:
        if element.kind == "S8R":
            a, b, c, d = (mesh.places[node - 1] for node in element.nodes[:4])
            across = [q - p for p, q in zip(a, c)], [q - p for p, q in zip(b, d)]
            (x, y, z), (u, v, w) = across
            normal = y * w - z * v, z * u - x * w, x * v - y * u
            found[element.part] += math.hypot(*normal) / 2
    return found


class WingModel(unittest.TestCase):
    def test_the_mesh_holds_the_parts_of_the_wing(self):
        for style in ("shell", "carbon-spar-ribs", "wood-ribs"):
            with self.subTest(style):
                models = study(style)
                aircraft = models.evaluate(PLAIN, STUDY.size(PLAIN))
                mesh = Mesh(Wing.of(models, aircraft))
                wing, found = mesh.wing, areas(mesh)
                coverage = 1.0 if wing.style.closed else wing.style.web_place
                planform = wing.half_span * (wing.root_chord + wing.tip_chord) / 2
                for side in ("lower skin", "upper skin"):
                    self.assertGreater(found[side], coverage * planform)
                    self.assertLess(found[side], 1.25 * coverage * planform)
                self.assertAlmostEqual(found["upper cap"], found["lower cap"])
                lift = wing.lift_strips(100.0, 20)
                self.assertAlmostEqual(sum(lift), 50.0)

    def test_the_mesh_follows_the_airfoil_of_the_study(self):
        places = [x / 40 for x in range(41)]
        half = [0.144 * math.sqrt(x) * (1 - x) for x in places]
        top = [(x, y + 0.25 * x * (1 - x)) for x, y in zip(places, half)]
        low = [(x, -y) for x, y in zip(places, half)]
        own = Airfoil("own", top[::-1] + low[1:])
        models = replace(study("shell"), airfoil=own)
        aircraft = models.evaluate(PLAIN, models.size(PLAIN))
        mesh = Mesh(Wing.of(models, aircraft), Fineness(span=2))
        root = [mesh.places[node - 1] for node in mesh.root()]
        height = max(z for _, _, z in root) - min(z for _, _, z in root)
        self.assertAlmostEqual(height / mesh.wing.root_chord, own.thickness, delta=0.01)

    def test_a_missing_program_says_how_to_get_it(self):
        with mock.patch.dict(os.environ, {"CALCULIX": "no-such-program"}):
            with self.assertRaisesRegex(RuntimeError, "Install CalculiX from"):
                STUDY.refine(PLAIN, checks.calculix)

    @unittest.skipUnless(shutil.which(CALCULIX), "CalculiX is not installed")
    def test_the_formulas_agree_with_calculix(self):
        for style in ("shell", "carbon-spar-ribs", "wood-ribs"):
            with self.subTest(style):
                models = study(style)
                [found] = checks.calculix(models, [models.size(PLAIN)])
                self.assertAlmostEqual(found["wing bending stiffness"], 1.0, delta=0.15)
                self.assertAlmostEqual(found["wing strength"], 1.0, delta=0.10)


if __name__ == "__main__":
    unittest.main()
