"""Sizes small battery aircraft for a mission and compares concepts.

Describe a mission and the concepts that you allow in a :class:`Study`. Call
:meth:`Study.solve` to get a :class:`Result`, and :meth:`Result.report` to write a page that
shows the reasons.

All quantities are in SI units: metres, kilograms, seconds, watts, volts, and kelvin.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass, field, replace
from os import PathLike
from pathlib import Path
from typing import Literal

from . import _native

__all__ = [
    "Avionics",
    "Concept",
    "Contender",
    "Estimate",
    "Failure",
    "Mission",
    "Result",
    "Rules",
    "Study",
    "Style",
]


@dataclass(frozen=True, kw_only=True)
class Mission:
    """A flight in one direction at a constant airspeed."""

    payload_mass: float
    """In kilograms."""
    payload_size: tuple[float, float, float]
    """Length, width, and height in metres. The length lies along the body."""
    distance: float
    """Over the ground, in metres."""
    time_limit: float
    """For the whole distance, in seconds. The climb is part of it."""
    headwind: float
    """Against the aircraft for the whole distance, in metres per second."""
    stall_speed: float
    """Highest airspeed at which the aircraft may stall at takeoff mass, in metres per
    second."""
    climb_rate: float
    """Lowest rate of climb at cruise speed, in metres per second."""
    climb_height: float
    """Height that the aircraft climbs after launch, in metres."""
    battery_reserve: float
    """Share of the battery energy that is left at landing, from 0 up to 1."""
    altitude: float = 0.0
    """Height of the flight above sea level in metres, for the density of the air."""
    temperature: float = 288.15
    """Of the air, in kelvin."""


@dataclass(frozen=True)
class Concept:
    """One kind of aircraft to size. The results use its name."""

    name: str
    flaps: bool
    """Plain flaps on the inner part of the wing, which the aircraft lowers to fly slowly."""
    motors: Literal[1, 2]
    """One in the nose, or two on the wing."""
    tail: Literal["conventional", "vee"] = "conventional"
    """A horizontal tail with a fin, or a V tail."""


@dataclass(frozen=True, kw_only=True)
class Style:
    """How the aircraft is built."""

    wing: Literal["wood-ribs", "carbon-spar-ribs", "shell"]
    """``wood-ribs`` has a wood spar and ribs under film. ``carbon-spar-ribs`` has a carbon
    spar, a sandwich nose box, and wood ribs under film. ``shell`` has a composite skin that
    carries load over a foam core."""
    tail: Literal["film", "shell"]
    """An open wood frame under film, or a composite skin over a foam core."""
    body: Literal["wood-frame", "shell"]
    """A wood truss under film, or a moulded composite shell."""
    landing_gear: bool
    """Whether the aircraft has one. Its mass is a share of the takeoff mass."""


@dataclass(frozen=True, kw_only=True)
class Avionics:
    """Autopilot, radio, servos, and wiring."""

    mass: float
    """In kilograms."""
    power: float
    """That the avionics draw for the whole flight, in watts."""
    flap_mass: float
    """Of the extra servos and hinges of a wing with flaps, in kilograms. Concepts without
    flaps do not use it."""


@dataclass(frozen=True, kw_only=True)
class Rules:
    """Design rules that hold for every concept. ``None`` keeps the default."""

    static_margin: float | None = None
    """Distance from the centre of gravity to the neutral point, divided by the mean chord of
    the wing. The default is 0.05."""
    manoeuvre_factor: float | None = None
    """Lift in a manoeuvre, divided by weight. The default is 3.8."""
    gust_speed: float | None = None
    """Speed of a sharp vertical gust, in metres per second. The default is 9."""
    safety_factor: float | None = None
    """Ultimate load divided by limit load. The default is 1.5."""
    landing_factor: float | None = None
    """Load that a hard landing puts on the tail, divided by the weight of the tail. The
    default is 4."""
    speed_margin: float | None = None
    """Highest airspeed that the structure is built for, divided by the cruise airspeed. The
    default is 1.25."""
    tail_volume: float | None = None
    """Area of the horizontal tail times tail arm, divided by wing area times mean chord. The
    default is 0.5."""
    fin_volume: float | None = None
    """Fin area times tail arm, divided by wing area times wing span. The default is 0.04."""
    boom_slope: float | None = None
    """Largest angle that the tail boom bends through under load, in radians. The default is
    0.02."""
    tail_max_lift: float | None = None
    """Largest lift coefficient of the tail, up or down. The default is 0.8."""
    propeller_to_body: float | None = None
    """Smallest diameter of a propeller on the nose, divided by the mean of the body's width
    and height. The default is 2."""
    tail_cone: float | None = None
    """Length of the body behind the payload, divided by its width or height, whichever is
    larger. The default is 2."""
    tip_speed: float | None = None
    """Highest speed of the propeller tips, in metres per second. The default is 170."""


@dataclass(frozen=True)
class Estimate:
    """A value with its 90% range. ``high`` is infinite when nothing bounds it."""

    value: float
    low: float
    high: float


@dataclass(frozen=True)
class Contender:
    """The lightest aircraft of a concept that flies the mission."""

    name: str
    mass: Estimate
    """At takeoff, in kilograms. The high end is infinite when the concept may not be able to
    fly the mission."""
    behind: Estimate
    """Takeoff mass above that of the lightest concept, in kilograms."""
    ties: bool
    """Whether the concept ties for the lowest mass."""
    wing_span: float
    """In metres."""
    wing_area: float
    """In square metres."""
    airspeed: float
    """In cruise, in metres per second."""
    masses: dict[str, float]
    """Kilograms of each part. They add up to the takeoff mass."""
    controlling: list[str]
    """Requirements with no room left."""
    costs: dict[str, float] | None
    """Kilograms of takeoff mass for one more unit of each requirement. It is ``None``
    when the mass does not change smoothly."""


@dataclass(frozen=True)
class Failure:
    """A concept that does not fly the mission."""

    name: str
    limiting: dict[str, float]
    """The requirements in the way, and the share that the closest aircraft misses each by.
    It is empty when the search found nothing at all."""
    flies_with: list[str]
    """The inputs that let the concept fly when one of them alone moves to an end of its
    range."""


@dataclass(frozen=True)
class Result:
    """What a study found."""

    winner: str | None
    """The lightest concept. It is ``None`` when others tie with it, when none flies, or when
    a concept that failed may fly after all."""
    ranked: list[Contender]
    """From the lightest to the heaviest."""
    failed: list[Failure]
    _solved: _native.Solved = field(repr=False, compare=False)

    def report(self, path: str | PathLike[str]) -> Path:
        """Writes the report as one HTML file, and returns its path."""
        path = Path(path)
        path.write_text(self._solved.report(), encoding="utf-8")
        return path


_MOST_STARTS = 1000
"""More would take hours, and far more would run out of memory."""


@dataclass(frozen=True, kw_only=True)
class Study:
    """A mission, and the concepts that may fly it."""

    mission: Mission
    concepts: Sequence[Concept]
    style: Style
    avionics: Avionics
    battery_voltage: float
    """Of the full battery with no current, in volts."""
    rules: Rules = Rules()
    starts: int = 16
    """Points from which to look for the lightest aircraft. More take longer, and are less
    likely to miss it."""

    def solve(self) -> Result:
        """Sizes every concept, and compares them.

        This can take a minute or two, and Ctrl+C has no effect until it ends. It raises
        :class:`ValueError` when a number or a name in the study is not valid.
        """
        concepts = list(self.concepts)
        if not concepts:
            raise ValueError("a study needs at least one concept")
        if not all(isinstance(concept.name, str) for concept in concepts):
            raise ValueError("the name of a concept must be text")
        names = {concept.name.strip() for concept in concepts}
        if "" in names or len(names) < len(concepts):
            raise ValueError("each concept needs a name of its own")
        if not isinstance(self.starts, int) or not 1 <= self.starts <= _MOST_STARTS:
            raise ValueError(f"a study needs a whole number of 1 to {_MOST_STARTS} starts")
        study = asdict(replace(self, concepts=concepts))
        study["rules"] = {
            name: value for name, value in study["rules"].items() if value is not None
        }
        solved = _native.solve(json.dumps(study, allow_nan=False))
        summary = json.loads(solved.summary())
        return Result(
            winner=summary["winner"],
            ranked=[_contender(contender) for contender in summary["ranked"]],
            failed=[
                Failure(**failure | {"limiting": dict(failure["limiting"])})
                for failure in summary["failed"]
            ],
            _solved=solved,
        )


def _contender(contender: dict) -> Contender:
    costs = contender["costs"]
    return Contender(
        **contender
        | {
            "mass": _estimate(contender["mass"]),
            "behind": _estimate(contender["behind"]),
            "masses": dict(contender["masses"]),
            "costs": None if costs is None else dict(costs),
        }
    )


def _estimate(ends: list[float | None]) -> Estimate:
    value, low, high = ends
    return Estimate(
        value,
        -math.inf if low is None else low,
        math.inf if high is None else high,
    )
