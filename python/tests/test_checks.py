"""The models that go to CalculiX and SU2. Tests that solve one need its program."""

import math
import os
import shutil
import sys
import unittest
from collections import defaultdict
from dataclasses import replace
from unittest import mock

from test_study import PLAIN, STUDY

from mainspar import Airfoil, Style, checks
from mainspar.checks._body import WALL, mesh, outline
from mainspar.checks._calculix import CALCULIX, WingTest, test_wing
from mainspar.checks._program import Program
from mainspar.checks._su2 import SU2
from mainspar.checks._wing import Fineness, Mesh, Wing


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

    @unittest.skipUnless(shutil.which(CALCULIX.words()[0]), "CalculiX is not installed")
    def test_the_formulas_agree_with_calculix(self):
        for style in ("shell", "carbon-spar-ribs", "wood-ribs"):
            with self.subTest(style):
                models = study(style)
                [found] = checks.calculix(models, [models.size(PLAIN)])
                self.assertAlmostEqual(found["wing bending stiffness"], 1.0, delta=0.15)
                self.assertAlmostEqual(found["wing strength"], 1.0, delta=0.10)

    @unittest.skipUnless(shutil.which(CALCULIX.words()[0]), "CalculiX is not installed")
    def test_a_wing_holds_its_ultimate_lift(self):
        for style, name, value in (
            ("shell", "wing_taper", 0.4),
            ("shell", "wing_taper", 1.0),
            ("carbon-spar-ribs", "wing_span", 3.2),
        ):
            with self.subTest(style, fixed=(name, value)):
                models = replace(study(style), fixed={name: value})
                found = test_wing(models, models.size(PLAIN))
                self.assertGreater(min(found.strength.values()), 1.0)

    def test_a_check_never_makes_a_wing_weaker(self):
        for strengths, expected in (((1.2, 1.3), 1.0), ((0.9, 1.2), 0.9)):
            found = [WingTest(1.0, 1.0, {"web": 2.0, "upper skin": own}, 1.0) for own in strengths]
            with mock.patch.object(checks, "test_wing", side_effect=found):
                better = checks.calculix(STUDY, [None, None])
            self.assertEqual([own["wing strength"] for own in better], [expected, expected])


class BodyModel(unittest.TestCase):
    def setUp(self):
        self.aircraft = STUDY.evaluate(PLAIN, STUDY.size(PLAIN))
        self.body = self.aircraft.design.body
        self.radius = self.body.width / 2 / self.body.length
        self.outside = outline(self.body, self.radius)

    def test_the_outside_is_the_body_with_smooth_edges(self):
        xs, radii = zip(*self.outside)
        self.assertEqual(sorted(xs), list(xs))
        self.assertEqual((radii[0], radii[-1]), (0.0, 0.0))
        self.assertAlmostEqual(max(radii), self.radius)
        slopes = [
            math.atan2(d - b, c - a) for (a, b), (c, d) in zip(self.outside, self.outside[1:])
        ]
        self.assertLess(max(abs(b - a) for a, b in zip(slopes, slopes[1:])), math.radians(6))

    def test_the_first_elements_are_thin_enough(self):
        reynolds, middle, row = 1e6, 110, 221
        lines = mesh(self.outside, reynolds).splitlines()
        first = next(i for i, line in enumerate(lines) if line.startswith("NPOIN")) + 1
        wall, next_to_it = (
            tuple(map(float, lines[first + i].split())) for i in (middle, middle + row)
        )
        height = math.dist(wall, next_to_it)
        self.assertAlmostEqual(height * reynolds, WALL, delta=0.01 * WALL)

    def test_a_missing_program_says_how_to_get_it(self):
        with mock.patch.dict(os.environ, {"SU2": "no-such-program"}):
            with self.assertRaisesRegex(RuntimeError, "Install SU2 from"):
                STUDY.refine(PLAIN, checks.su2)

    @unittest.skipUnless(os.name == "nt", "only Windows has such paths")
    def test_a_path_may_have_backslashes(self):
        with mock.patch.dict(os.environ, {"SU2": r"C:\tools\SU2_CFD.exe"}):
            self.assertEqual(SU2.words(), ["C:/tools/SU2_CFD.exe"])

    def test_a_program_without_a_result_is_an_error(self):
        silent = Program("Silent", f'"{sys.executable}" -c', "nowhere", "NO_SUCH_VARIABLE")
        with self.assertRaisesRegex(RuntimeError, "Silent stopped"):
            silent.run(".", "pass", "result.txt")

    @unittest.skipUnless(shutil.which(SU2.words()[0]), "SU2 is not installed")
    def test_the_formula_agrees_with_su2(self):
        [found] = checks.su2(STUDY, [self.aircraft])
        ratio = found["body drag"] / self.aircraft.performance.drag.body
        self.assertAlmostEqual(ratio, 0.85, delta=0.15)


if __name__ == "__main__":
    unittest.main()
