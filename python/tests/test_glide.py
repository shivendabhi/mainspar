import random
import unittest

from mainspar.checks import Glide, glide_drag

MASS, DRAG, AIRSPEED = 3.0, 2.5, 16.0
SINK = DRAG * AIRSPEED / (MASS * 9.80665)


def flights(chance, count):
    """Glides there and back in a wind, as a height sensor and the speed over ground show them."""
    wind = chance.uniform(-6, 6)
    for _ in range(count):
        gusts = [wind + chance.gauss(0, 0.5) for _ in range(2)]
        speeds = AIRSPEED + gusts[0], AIRSPEED - gusts[1]
        rising = chance.gauss(0, 0.15)
        lost = 40 * (SINK - rising) + chance.gauss(0, 0.5)
        yield Glide(lost, 40, sum(speeds) / 2)


class GlideDrag(unittest.TestCase):
    def test_the_range_holds_the_right_drag_in_nine_of_ten_tests(self):
        chance = random.Random(1)
        for count in (4, 10):
            found = [glide_drag(MASS, list(flights(chance, count))) for _ in range(4000)]
            held = sum(own.low < DRAG < own.high for own in found) / len(found)
            self.assertAlmostEqual(held, 0.9, delta=0.02)

    def test_glides_without_scatter_give_the_drag(self):
        found = glide_drag(MASS, [Glide(30 * SINK, 30, AIRSPEED)] * 4)
        self.assertAlmostEqual(found.value, DRAG)
        self.assertAlmostEqual(found.high, DRAG)

    def test_too_few_glides_are_an_error(self):
        with self.assertRaisesRegex(ValueError, "at least 4 glides"):
            glide_drag(MASS, [Glide(20, 30, AIRSPEED)] * 3)


if __name__ == "__main__":
    unittest.main()
