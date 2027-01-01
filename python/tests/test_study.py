"""Run these with ``python -m unittest discover python/tests`` after installing the package."""

import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from mainspar import (
    Airfoil,
    Avionics,
    Concept,
    Mission,
    NoAircraft,
    Rules,
    Score,
    Study,
    Style,
    sweep,
)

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


def _outline(camber, thickness):
    points = []
    for step in range(-40, 41):
        x = 0.5 * (1 - math.cos(math.pi * step / 40))
        half = 5 * thickness * (
            0.2969 * math.sqrt(x)
            + x * (-0.1260 + x * (-0.3516 + x * (0.2843 - 0.1015 * x)))
        )
        points.append((x, 4 * camber * x * (1 - x) + (half if step <= 0 else -half)))
    return points


class StudyTest(unittest.TestCase):
    def test_solves_a_study(self):
        result = STUDY.solve()
        [plain] = result.ranked
        self.assertEqual(result.winner, "plain")
        self.assertEqual(result.failed, [])
        aircraft = plain.aircraft
        self.assertAlmostEqual(plain.merit.value, 7.46, delta=0.01)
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
        alone = STUDY.sensitivities(PLAIN, aircraft)
        self.assertEqual(alone[0].name, plain.sensitivities[0].name)

    def test_sizing_keeps_a_fixed_span_and_an_aircraft_can_be_flown_again(self):
        studies = [replace(STUDY, fixed={"wing_span": span}) for span in (2.6, 3.0, 3.4)]
        found = sweep(studies, PLAIN)
        self.assertEqual([one.design.wing.surface.span for one in found], [2.6, 3.0, 3.4])
        again = STUDY.evaluate(PLAIN, found[1])
        self.assertAlmostEqual(again.takeoff_mass, found[1].takeoff_mass, places=9)
        longer = STUDY.evaluate(PLAIN, found[1].unknowns | {"wing_span": 3.1})
        self.assertTrue(any(own.excess > 1e-3 for own in longer.requirements))

    def test_the_wing_keeps_the_airfoil_of_a_file(self):
        points = _outline(camber=0.025, thickness=0.12)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "own.dat")
            path.write_text("Own\n" + "\n".join(f"{x:.6f} {y:.6f}" for x, y in points))
            airfoil = Airfoil.read(path)
        self.assertEqual(airfoil.name, "Own")
        self.assertAlmostEqual(airfoil.camber, 0.025, delta=2e-4)
        self.assertAlmostEqual(airfoil.thickness, 0.12, delta=2e-4)
        wing = replace(STUDY, airfoil=airfoil).size(PLAIN).design.wing
        self.assertAlmostEqual(wing.camber, airfoil.camber)
        self.assertAlmostEqual(wing.surface.thickness_ratio, airfoil.thickness)
        with self.assertRaisesRegex(ValueError, "the outline of `Half` has 10 points"):
            Airfoil("Half", points[:10])
        # Lists, as other programs give them, make the same airfoil.
        self.assertEqual(hash(Airfoil("Own", [list(at) for at in airfoil.outline])), hash(airfoil))

    def test_airfoils_are_ranked_or_not_judged(self):
        thin = Airfoil("thin", _outline(camber=0.025, thickness=0.10))
        flat = Airfoil("flat", _outline(camber=0.0, thickness=0.10))
        found = STUDY.airfoils(PLAIN, [thin, flat])
        self.assertEqual({own.name for own in found.ranked}, {"NACA four-digit", "thin"})
        best, second = found.ranked
        self.assertEqual(best.behind, 0.0)
        self.assertTrue(second.ties)
        self.assertGreater(second.merit_when_rough, second.merit)
        self.assertAlmostEqual(second.aircraft.takeoff_mass, second.merit, places=6)
        self.assertEqual(second.points[0].name, "cruise and climb")
        self.assertIn("wing_camber", found.not_judged["flat"])
        with self.assertRaisesRegex(ValueError, "a name of its own"):
            STUDY.airfoils(PLAIN, [thin, thin])

    def test_a_changed_airfoil_comes_with_the_case_against_it(self):
        start = Airfoil("start", _outline(camber=0.025, thickness=0.10))
        found = replace(STUDY, airfoil=start, starts=1).custom_airfoil(PLAIN)
        self.assertLess(found.merit, found.start_merit)
        self.assertAlmostEqual(found.airfoil.camber, start.camber, delta=5e-3)
        self.assertTrue(any("15% of the airfoil drag" in reason for reason in found.against))
        again = replace(STUDY, airfoil=found.airfoil).size(PLAIN)
        self.assertLess(again.takeoff_mass, replace(STUDY, airfoil=start).size(PLAIN).takeoff_mass)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "changed.dat")
            found.airfoil.write(path)
            self.assertAlmostEqual(Airfoil.read(path).camber, found.airfoil.camber, delta=1e-4)
        with self.assertRaisesRegex(ValueError, "needs an airfoil"):
            STUDY.custom_airfoil(PLAIN)

    def test_the_steps_arrive_at_the_aircraft_that_sizing_finds(self):
        steps = STUDY.steps(PLAIN, guesses={"lift_to_drag": 10.0})
        self.assertEqual(steps.closure.lift_to_drag, 10.0)
        self.assertLess(abs(steps.gap), 0.01)
        self.assertLess(steps.last.takeoff_mass, steps.first.takeoff_mass)
        self.assertEqual(steps.decisions[0].name, "wing_span")

    def test_a_built_aircraft_has_parts_and_step_files(self):
        ideal = STUDY.size(PLAIN)
        built = STUDY.build(PLAIN, ideal)
        # The parts of a shell body weigh less than the mass list estimates.
        self.assertAlmostEqual(
            built.aircraft.takeoff_mass / ideal.takeoff_mass, 1.0, delta=0.05
        )
        self.assertTrue(all(own.excess < 1e-6 for own in built.aircraft.requirements))
        for line, mass in built.masses.items():
            self.assertAlmostEqual(mass, built.aircraft.masses[line], delta=0.005)
        groups = [built.wing, *built.tail, built.body]
        self.assertEqual(len(built.parts), sum(len(own.parts) for own in groups))
        self.assertEqual(len(built.tail), 2)
        self.assertIn("wing skin", built.wing.masses)
        self.assertIn("boom", built.body.masses)
        self.assertEqual((built.wing.ribs, built.wing.rib_spacing), (0, None))
        with tempfile.TemporaryDirectory() as folder:
            for own in [built, *groups]:
                path = Path(folder, "parts.step")
                own.write(path)
                solids = path.read_text().count("MANIFOLD_SOLID_BREP")
                equipment = len(built.body.equipment) if own in (built, built.body) else 0
                self.assertEqual(solids, len(own.parts) + equipment)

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

        def bodies(study, aircraft):
            return [body(own.unknowns) for own in aircraft]

        rounds, study = STUDY.refine(PLAIN, bodies, along=["wing_x"])
        last = rounds[-1]
        self.assertGreater(len(rounds), 1)
        self.assertAlmostEqual(last.masses["body"], body(last.unknowns)["body"], places=2)
        self.assertAlmostEqual(study.size(PLAIN).takeoff_mass, last.takeoff_mass, places=3)

    def test_refining_that_does_not_settle_is_an_error(self):
        masses = iter([0.5, 1.5])

        def restless(study, aircraft):
            mass = next(masses)
            return [{"body": mass} for _ in aircraft]

        with self.assertRaisesRegex(RuntimeError, "still changes after 2 rounds"):
            STUDY.refine(PLAIN, restless, rounds=2)
        with self.assertRaisesRegex(ValueError, "at least two rounds"):
            STUDY.refine(PLAIN, restless, rounds=1)

    def test_each_design_needs_its_own_numbers(self):
        with self.assertRaisesRegex(ValueError, "each design needs its own"):
            STUDY.refine(PLAIN, lambda study, aircraft: [{"body": 0.5}])

    def test_a_v_tail_makes_a_different_aircraft(self):
        concepts = [*STUDY.concepts, Concept("vee", flaps=False, motors=1, tail="vee")]
        result = replace(STUDY, concepts=concepts).solve()
        masses = {contender.name: contender.merit.value for contender in result.ranked}
        self.assertNotAlmostEqual(masses["vee"], masses["plain"], places=4)
        self.assertIsNone(result.winner)
        self.assertTrue(all(contender.ties for contender in result.ranked))

    def test_a_mission_too_far_names_what_is_in_the_way(self):
        far = replace(STUDY.mission, distance=5e6, time_limit=1e5)
        result = replace(STUDY, mission=far).solve()
        self.assertIsNone(result.winner)
        self.assertEqual(result.ranked, [])
        self.assertIn("battery energy", [own.name for own in result.failed[0].limiting])
        self.assertIsInstance(replace(STUDY, mission=far).size(PLAIN), NoAircraft)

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
            "can be from": replace(STUDY, fixed={"wing_span": 90.0}),
            "above zero": replace(STUDY, score=Score(lambda flown: -1.0)),
        }
        for word, study in cases.items():
            with self.subTest(word), self.assertRaisesRegex(ValueError, word):
                study.solve()


if __name__ == "__main__":
    unittest.main()
