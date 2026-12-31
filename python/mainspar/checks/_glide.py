"""Drag of a real aircraft from glides with the motor off."""

import math
from collections.abc import Sequence
from statistics import NormalDist, fmean, stdev
from typing import NamedTuple

from .. import Estimate

GRAVITY = 9.80665
FEWEST = 4


class Glide(NamedTuple):
    """A part of a flight at a steady airspeed with the motor off."""

    height_lost: float
    """In metres."""
    seconds: float
    airspeed: float
    """True airspeed in metres per second."""


def glide_drag(takeoff_mass: float, glides: Sequence[Glide]) -> Estimate:
    """Drag of an aircraft in newtons, with its 90% range from the scatter of the glides.

    The weight does as much work on the way down as the drag, so the drag is the weight times
    the sink speed over the airspeed. The range does not cover errors that all glides share, such
    as an airspeed sensor that reads too low.
    """
    if len(glides) < FEWEST:
        raise ValueError(f"the drag needs at least {FEWEST} glides")
    if not all(seconds > 0 and airspeed > 0 for _, seconds, airspeed in glides):
        raise ValueError("the time and the airspeed of a glide must be above zero")
    weight = takeoff_mass * GRAVITY
    drags = [weight * lost / (seconds * airspeed) for lost, seconds, airspeed in glides]
    mean = fmean(drags)
    spread = _student(len(drags) - 1) * stdev(drags) / math.sqrt(len(drags))
    return Estimate(mean, mean - spread, mean + spread)


def _student(freedom: int) -> float:
    """Where Student's distribution leaves 5% on each side. Abramowitz and Stegun, 26.7.5."""
    z = NormalDist().inv_cdf(0.95)
    return (
        z
        + (z**3 + z) / (4 * freedom)
        + (5 * z**5 + 16 * z**3 + 3 * z) / (96 * freedom**2)
        + (3 * z**7 + 19 * z**5 + 17 * z**3 - 15 * z) / (384 * freedom**3)
    )
