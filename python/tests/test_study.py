"""Run these with ``python -m unittest discover python/tests`` after installing the package."""

import unittest
from dataclasses import replace

from mainspar import Avionics, Concept, Mission, NoAircraft, Rules, Score, Study, Style, sweep

PLAIN = Concept("plain", flaps=False, motors=1)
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
    concepts=[PLAIN],
    style=Style(wing="shell", tail="shell", body="shell", landing_gear=False),
    avionics=Avionics(mass=0.35, power=10.0, flap_mass=0.08),
    battery_voltage=25.2,
    starts=4,
)


class StudyTest(unittest.TestCase):
    def test_solves_a_study(self):
        result = STUDY.solve()
        [plain] = result.ranked
        self.assertEqual(result.winner, "plain")
        self.assertEqual(result.failed, [])
        aircraft = plain.aircraft
        self.assertAlmostEqual(plain.merit.value, 7.02, delta=0.01)
        self.assertAlmostEqual(aircraft.takeoff_mass, plain.merit.value, places=9)
        self.assertAlmostEqual(sum(aircraft.masses.values()), plain.merit.value, places=5)
        self.assertLess(plain.merit.low, plain.merit.value)
        self.assertIn("stall speed", aircraft.controlling)
        self.assertNotIn("takeoff mass adds up", aircraft.controlling)
        self.assertGreater(aircraft.performance.drag.induced, 0.0)
        slopes = {own.name: own.per_percent for own in plain.sensitivities}
        self.assertGreater(slopes["distance"], 0.0)
        self.assertLess(slopes["battery.energy_per_mass"], 0.0)
        self.assertFalse(plain.ties)

    def test_sizing_keeps_a_fixed_span_and_an_aircraft_can_be_flown_again(self):
        studies = [replace(STUDY, fixed={"wing_span": span}) for span in (2.6, 3.0, 3.4)]
        found = sweep(studies, PLAIN)
        self.assertEqual([one.design.wing.surface.span for one in found], [2.6, 3.0, 3.4])
        again = STUDY.evaluate(PLAIN, found[1])
        self.assertAlmostEqual(again.takeoff_mass, found[1].takeoff_mass, places=9)
        longer = STUDY.evaluate(PLAIN, found[1].unknowns | {"wing_span": 3.1})
        self.assertTrue(any(own.excess > 1e-3 for own in longer.requirements))

    def test_the_steps_arrive_at_the_aircraft_that_sizing_finds(self):
        steps = STUDY.steps(PLAIN, guesses={"lift_to_drag": 10.0})
        self.assertEqual(steps.closure.lift_to_drag, 10.0)
        self.assertLess(abs(steps.gap), 0.01)
        self.assertLess(steps.last.takeoff_mass, steps.first.takeoff_mass)
        self.assertEqual(steps.decisions[0].name, "wing_span")

    def test_a_score_opens_the_distance(self):
        score = Score(lambda flown: flown.distance / 1e3, distance=(20e3, 500e3))
        mission = replace(STUDY.mission, max_takeoff_mass=8.0)
        aircraft = replace(STUDY, mission=mission, score=score).size(PLAIN)
        self.assertAlmostEqual(aircraft.takeoff_mass, 8.0, places=4)
        self.assertGreater(aircraft.flown.distance, 100e3)

    def test_an_exception_in_a_score_reaches_the_caller(self):
        study = replace(STUDY, score=Score(lambda flown: flown.laps))
        with self.assertRaisesRegex(AttributeError, "laps"):
            study.size(PLAIN)

    def test_better_numbers_correct_the_models(self):
        first = STUDY.size(PLAIN)
        study = STUDY.corrected(PLAIN, first, {"wing": 1.3, "drag": 12.0}, "a scale")
        same = study.evaluate(PLAIN, first)
        [wing] = [part for part in same.parts if part.name == "wing"]
        self.assertAlmostEqual(wing.mass, 1.3)
        self.assertEqual(wing.source, "a scale")
        drag = same.performance.drag
        self.assertAlmostEqual(sum(vars(drag).values()), 12.0)
        self.assertGreater(study.size(PLAIN).takeoff_mass, first.takeoff_mass)

    def test_refining_ends_at_the_better_numbers(self):
        def body(design):
            return {"body": 0.5 + 0.1 * design["body_length"]}

        rounds, study = STUDY.refine(PLAIN, body, along=["wing_x"])
        last = rounds[-1]
        self.assertGreater(len(rounds), 1)
        self.assertAlmostEqual(last.masses["body"], body(last.unknowns)["body"], places=2)
        self.assertAlmostEqual(study.size(PLAIN).takeoff_mass, last.takeoff_mass, places=3)

    def test_a_v_tail_makes_a_different_aircraft(self):
        concepts = [*STUDY.concepts, Concept("vee", flaps=False, motors=1, tail="vee")]
        result = replace(STUDY, concepts=concepts).solve()
        masses = {contender.name: contender.merit.value for contender in result.ranked}
        self.assertNotAlmostEqual(masses["vee"], masses["plain"], places=4)
        self.assertIsNone(result.winner)
        self.assertTrue(all(contender.ties for contender in result.ranked))

    def test_a_mission_too_far_names_what_is_in_the_way(self):
        far = replace(STUDY.mission, distance=5e6, time_limit=1e5)
        result = replace(STUDY, mission=far, starts=2).solve()
        self.assertIsNone(result.winner)
        self.assertEqual(result.ranked, [])
        self.assertIn("battery energy", [own.name for own in result.failed[0].limiting])
        self.assertIsInstance(replace(STUDY, mission=far, starts=2).size(PLAIN), NoAircraft)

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
            "wingspan": replace(STUDY, fixed={"wingspan": 3.0}),
            "can be fixed from": replace(STUDY, fixed={"wing_span": 90.0}),
            "above zero": replace(STUDY, score=Score(lambda flown: -1.0)),
        }
        for word, study in cases.items():
            with self.subTest(word), self.assertRaisesRegex(ValueError, word):
                study.solve()


if __name__ == "__main__":
    unittest.main()
