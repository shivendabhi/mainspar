"""Run these with ``python -m unittest discover python/tests`` after installing the package."""

import copy
import re
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from mainspar import Avionics, Concept, Mission, Rules, Study, Style

STUDY = Study(
    mission=Mission(
        payload_mass=2.0,
        payload_size=(0.3, 0.12, 0.12),
        distance=100e3,
        time_limit=3600.0,
        headwind=5.0,
        stall_speed=12.0,
        climb_rate=2.0,
        climb_height=120.0,
        battery_reserve=0.2,
    ),
    concepts=[Concept("plain", flaps=False, motors=1)],
    style=Style(wing="shell", tail="shell", body="shell", landing_gear=False),
    avionics=Avionics(mass=0.35, power=10.0, flap_mass=0.08),
    battery_voltage=25.2,
    starts=4,
)


class StudyTest(unittest.TestCase):
    def test_solves_and_writes_a_report(self):
        result = STUDY.solve()
        [plain] = result.ranked
        self.assertEqual(result.winner, "plain")
        self.assertEqual(result.failed, [])
        self.assertAlmostEqual(plain.mass.value, 7.41, delta=0.01)
        self.assertAlmostEqual(sum(plain.masses.values()), plain.mass.value, places=9)
        self.assertLess(plain.mass.low, plain.mass.value)
        self.assertIn("stall speed", plain.controlling)
        self.assertGreater(plain.costs["distance"], 0.0)
        self.assertNotIn("takeoff mass adds up", plain.controlling)
        self.assertFalse(plain.ties)
        self.assertEqual(copy.deepcopy(result), result)
        with tempfile.TemporaryDirectory() as folder:
            page = result.report(Path(folder) / "report.html").read_text("utf-8")
        self.assertTrue(re.search(r"<h1>.*plain.* flies this mission</h1>", page))

    def test_a_v_tail_makes_a_different_aircraft(self):
        concepts = [*STUDY.concepts, Concept("vee", flaps=False, motors=1, tail="vee")]
        result = replace(STUDY, concepts=concepts).solve()
        masses = {contender.name: contender.mass.value for contender in result.ranked}
        self.assertNotAlmostEqual(masses["vee"], masses["plain"], places=4)
        self.assertIsNone(result.winner)
        self.assertTrue(all(contender.ties for contender in result.ranked))
        with tempfile.TemporaryDirectory() as folder:
            page = result.report(Path(folder) / "report.html").read_text("utf-8")
        self.assertRegex(page, r"vee</span></td><td>without flaps</td><td>one</td><td>V</td>")

    def test_a_mission_too_far_names_what_is_in_the_way(self):
        far = replace(STUDY.mission, distance=5e6, time_limit=1e5)
        result = replace(STUDY, mission=far, starts=2).solve()
        self.assertIsNone(result.winner)
        self.assertEqual(result.ranked, [])
        self.assertIn("battery energy", result.failed[0].limiting)

    def test_numbers_that_make_no_sense_are_errors(self):
        cases = {
            "distance": replace(STUDY, mission=replace(STUDY.mission, distance=-1.0)),
            "temperature": replace(STUDY, mission=replace(STUDY.mission, temperature=15.0)),
            "voltage": replace(STUDY, battery_voltage=0.0),
            "avionics mass": replace(STUDY, avionics=replace(STUDY.avionics, mass=-1.0)),
            "safety factor": replace(STUDY, rules=Rules(safety_factor=-1.0)),
            "motors": replace(STUDY, concepts=[Concept("odd", flaps=False, motors=3)]),
            "vee": replace(STUDY, concepts=[Concept("odd", False, 1, tail="none")]),
            "fin volume above": replace(STUDY, rules=Rules(fin_volume=0.0)),
            "for a V tail": replace(
                STUDY,
                concepts=[Concept("flat", False, 1, tail="vee")],
                rules=Rules(fin_volume=0.002, tail_volume=2.0),
            ),
            "wood-ribs": replace(STUDY, style=replace(STUDY.style, wing="tin")),
            "concept": replace(STUDY, concepts=[]),
            "name of its own": replace(STUDY, concepts=STUDY.concepts * 2),
            "each concept needs": replace(STUDY, concepts=[Concept(" ", flaps=False, motors=1)]),
            "must be text": replace(STUDY, concepts=[Concept(None, flaps=False, motors=1)]),
            "1 to 1000 starts": replace(STUDY, starts=0),
            "to 1000 starts": replace(STUDY, starts=10**11),
            "whole number": replace(STUDY, starts=2.5),
            "a whole number": replace(STUDY, starts="3"),
        }
        for word, study in cases.items():
            with self.subTest(word), self.assertRaisesRegex(ValueError, word):
                study.solve()


if __name__ == "__main__":
    unittest.main()
