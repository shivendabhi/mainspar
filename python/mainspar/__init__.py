"""Sizes small battery aircraft for a mission.

A :class:`Study` describes the mission, the way you build, and what counts as best. Its
methods answer different questions:

- :meth:`Study.solve` compares concepts, with a 90% range for each.
- :meth:`Study.size` finds the best aircraft of one concept, and :func:`sweep` does so for
  a list of studies.
- :meth:`Study.airfoils` ranks airfoils for one concept, and :meth:`Study.custom_airfoil`
  changes one a little.
- :meth:`Study.evaluate` works out what an aircraft of given dimensions does.
- :meth:`Study.steps` arrives at an aircraft one decision at a time, and keeps a record.
- :meth:`Study.sensitivities` tells how much each input matters.
- :meth:`Study.build` turns the wing into parts, and writes them to a CAD file.
- :meth:`Study.corrected` and :meth:`Study.refine` correct the models with better numbers.

All quantities are in SI units, and angles are in radians.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Mapping, Sequence
from dataclasses import asdict, dataclass, field, replace
from os import PathLike
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Literal

from . import _native

__all__ = [
    "Aircraft",
    "Airfoil",
    "AirfoilResult",
    "Avionics",
    "BodyParts",
    "Built",
    "BuiltPart",
    "BuiltParts",
    "CapSize",
    "Concept",
    "Contender",
    "Correction",
    "CustomAirfoil",
    "Decision",
    "Driver",
    "Estimate",
    "Failure",
    "Flown",
    "Mission",
    "NoAircraft",
    "Part",
    "RankedAirfoil",
    "Requirement",
    "Result",
    "Rules",
    "Score",
    "Sensitivity",
    "Sketch",
    "Steps",
    "Study",
    "Style",
    "SurfaceParts",
    "Trial",
    "WingPoint",
    "sweep",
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
    max_takeoff_mass: float | None = None
    """In kilograms. ``None`` is no limit."""
    max_wing_span: float | None = None
    """In metres. ``None`` is no limit."""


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


@dataclass(frozen=True)
class Airfoil:
    """An airfoil for the wing, from the points of its outline."""

    name: str
    outline: Sequence[tuple[float, float]] = field(repr=False)
    """Around the airfoil from the trailing edge. The chord line may lie at an angle, and have
    any length."""
    lift_limit: Airfoil | None = field(default=None, repr=False)
    """A tested airfoil whose greatest lift this one may not pass."""
    camber: float = field(init=False)
    """Greatest height of the camber line, divided by chord."""
    thickness: float = field(init=False)
    """Greatest thickness, divided by chord."""

    def __post_init__(self) -> None:
        outline = tuple((float(x), float(y)) for x, y in self.outline)
        camber, thickness = _native.proportions(self.name, outline)
        object.__setattr__(self, "outline", outline)
        object.__setattr__(self, "camber", camber)
        object.__setattr__(self, "thickness", thickness)

    @classmethod
    def read(cls, path: str | PathLike[str]) -> Airfoil:
        """Reads a coordinate file, such as those of the University of Illinois."""
        # Old files can have letters in other encodings, in their first line.
        return cls(*_native.parse_dat(Path(path).read_text(encoding="utf-8", errors="replace")))

    def write(self, path: str | PathLike[str]) -> None:
        """Writes the name and the outline to a coordinate file, which has no place for
        ``lift_limit``."""
        points = (f"{x:.6f} {y:.6f}\n" for x, y in self.outline)
        Path(path).write_text(f"{self.name}\n{''.join(points)}", encoding="utf-8")

    def _input(self) -> dict:
        limit = self.lift_limit
        return {
            "name": self.name,
            "outline": self.outline,
            "lift_limit": None if limit is None else limit._input(),
        }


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
    """Load of a hard landing on the tail and on the mount of the landing gear, divided by the
    weight that they carry. The default is 4."""
    stall_margin: float | None = None
    """Lowest cruise airspeed, divided by the stall speed of the mission. The default is
    1.3."""
    speed_margin: float | None = None
    """Highest airspeed that the structure is built for, divided by the cruise airspeed. The
    default is 1.25."""
    wing_twist: float | None = None
    """Largest angle that the air turns the wing tips through in level flight at the highest
    airspeed, in radians. The default is 0.035."""
    twist_off_margin: float | None = None
    """Lowest airspeed at which the wing may twist off, divided by the highest airspeed. The
    default is 1.2."""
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
class Flown:
    """What an aircraft does on its mission, and what it takes to do it."""

    takeoff_mass: float
    payload_mass: float
    distance: float
    """Over the ground."""
    flight_time: float
    """For the whole distance, in seconds."""
    airspeed: float
    """In cruise."""
    energy_used: float
    """Energy that the flight takes out of the battery, in joules."""
    stored_energy: float
    """Energy of the full battery, in joules."""
    wing_span: float
    wing_area: float


@dataclass(frozen=True)
class Score:
    """A formula of yours that rates an aircraft. More is better.

    The formula must be above zero and change smoothly. A search cannot follow a score that
    moves in steps, such as whole laps. A score that always grows with the size of the
    aircraft also needs a limit, such as ``Mission.max_takeoff_mass``.
    """

    formula: Callable[[Flown], float]
    payload_mass: tuple[float, float] | None = None
    """Lowest and highest payload mass to try, in place of the one in the mission."""
    distance: tuple[float, float] | None = None
    """Lowest and highest distance to try, in place of the one in the mission."""


@dataclass(frozen=True)
class Estimate:
    """A value with its 90% range. ``high`` is infinite when nothing bounds it."""

    value: float
    low: float
    high: float


@dataclass(frozen=True)
class Part:
    """One line of the mass list."""

    name: str
    mass: float
    position: tuple[float, float, float]
    """From the nose: aft, to the right, and up."""
    source: str | None
    """Where the mass comes from. It is ``None`` for a mass that the models calculated."""


@dataclass(frozen=True)
class Requirement:
    """One thing that an aircraft must meet."""

    name: str
    kind: Literal["demand", "balance", "limit"]
    """A demand of the mission, a law of physics, or the limit of a part or a rule."""
    excess: float
    """How far the aircraft misses it. Zero or less meets it, and zero means that it holds the
    design back."""
    measure: Literal["share", "metres", "chords"]
    """Unit of ``excess``: a share of the limit, metres, or mean chords of the wing."""

    @property
    def is_tight(self) -> bool:
        """Whether the design has no room left in this requirement."""
        return self.excess > -1e-4


@dataclass(frozen=True)
class Aircraft:
    """One aircraft, and what it does on the mission."""

    unknowns: dict[str, float]
    """The numbers that sizing finds. Every other dimension follows from them. The names are
    those that ``Study.fixed`` takes."""
    flown: Flown
    parts: list[Part]
    """They add up to the takeoff mass."""
    requirements: list[Requirement]
    at_model_limit: list[str]
    """Unknowns that stopped at the edge of what the models cover."""
    design: SimpleNamespace
    """The dimensions, such as ``design.wing.surface.span``."""
    performance: SimpleNamespace
    """Lift, drag, stall, and power, such as ``performance.drag.induced``."""
    cruise: SimpleNamespace
    """The air, airspeed, and angles in cruise."""
    wing_flex: SimpleNamespace
    """How the wing bends and twists, what its spar measures from root to tip, and the washout
    to build."""

    @property
    def takeoff_mass(self) -> float:
        return self.flown.takeoff_mass

    @property
    def masses(self) -> dict[str, float]:
        """Kilograms of each part."""
        return {part.name: part.mass for part in self.parts}

    @property
    def controlling(self) -> list[str]:
        """Names of the requirements that hold the design back."""
        return [
            requirement.name
            for requirement in self.requirements
            if requirement.is_tight and requirement.kind != "balance"
        ]


@dataclass(frozen=True)
class NoAircraft:
    """No aircraft flies the mission."""

    limiting: list[Requirement]
    """The demands that the closest aircraft misses. It is empty when the search found nothing
    at all."""


@dataclass(frozen=True)
class Sensitivity:
    """How much the takeoff mass or the score changes with one number that went in."""

    name: str
    unit: str
    """Empty for a ratio."""
    value: float
    per_unit: float
    """Change for one more unit, if the design adapts."""

    @property
    def per_percent(self) -> float:
        """Change when the number is 1% larger."""
        return self.per_unit * self.value * 0.01


@dataclass(frozen=True)
class Driver:
    """How far one uncertain input moves a concept against the best one."""

    input: str
    at_low: float
    """Change of ``Contender.behind`` with the input at the low end of its range."""
    at_high: float


@dataclass(frozen=True)
class Contender:
    """The best aircraft of a concept that flies the mission."""

    name: str
    aircraft: Aircraft
    merit: Estimate
    """The takeoff mass in kilograms, or the score. When the concept may not be able to fly
    the mission, the high end of the mass is infinite, or the low end of the score is
    zero."""
    behind: Estimate
    """How much worse ``merit`` is than that of the best concept."""
    ties: bool
    """Whether the concept ties for the first place."""
    drivers: list[Driver]
    """What moves ``behind``, from the largest change to the smallest."""
    sensitivities: list[Sensitivity] | None
    """As :meth:`Study.sensitivities` gives them."""


@dataclass(frozen=True)
class Failure:
    """A concept that does not fly the mission."""

    name: str
    limiting: list[Requirement]
    """The demands that the closest aircraft misses. It is empty when the search found nothing
    at all."""
    flies_with: list[str]
    """The inputs that let the concept fly when one of them alone moves to an end of its
    range."""


@dataclass(frozen=True)
class Result:
    """What a comparison found."""

    winner: str | None
    """The best concept. It is ``None`` when others tie with it, when none flies, or when a
    concept that failed may fly after all."""
    ranked: list[Contender]
    """From the best to the worst."""
    failed: list[Failure]


@dataclass(frozen=True)
class WingPoint:
    """How the wing flies in one part of the mission, to look up in a wind tunnel test."""

    name: str
    lift_coefficient: float
    reynolds: float


@dataclass(frozen=True)
class RankedAirfoil:
    """An airfoil with the best aircraft that it gives."""

    name: str
    aircraft: Aircraft
    merit: float
    """The takeoff mass in kilograms, or the score."""
    behind: float
    """How much worse ``merit`` is than that of the best airfoil."""
    points: list[WingPoint]
    ties: bool
    """Whether the airfoil may be as good as the best. It is then behind by less than errors of
    10% in the drag of the airfoil and in its greatest lift are worth."""
    merit_at_low_reynolds: float | None = None
    """For an airfoil that ties, ``merit`` when the wing and tail act as they do at 70% of their
    Reynolds number. ``None`` when that gives no aircraft."""
    merit_when_rough: float | None = None
    """The same with turbulent flow from 5% of the chord, as on a rough or dirty surface."""


@dataclass(frozen=True)
class AirfoilResult:
    """What a comparison of airfoils found."""

    ranked: list[RankedAirfoil]
    """From the best to the worst. ``NACA four-digit`` is the airfoil that sizing takes when a
    study has none."""
    not_judged: dict[str, str]
    """The airfoils that the model is not sure about, with the reason. They may be better or
    worse than the others."""
    failed: dict[str, list[Requirement]]
    """The airfoils without an aircraft that flies the mission, with the demands that the closest
    one misses."""


@dataclass(frozen=True)
class CustomAirfoil:
    """A new shape close to the airfoil of a study, and the case against it."""

    airfoil: Airfoil
    """The new shape. Its greatest lift is limited to that of the start."""
    aircraft: Aircraft
    merit: float
    """Takeoff mass in kilograms, or the score."""
    start_merit: float
    """The same for the start, sized in the same way."""
    merit_with_predicted_lift: float | None
    """``merit`` with all the greatest lift that the model predicts for the new shape, which
    nobody has tested. ``None`` when the model is not sure."""
    against: list[str]
    """Why the start is the better choice. Empty when the new shape is worth it."""


@dataclass(frozen=True)
class CapSize:
    """One spar cap at a distance from the root, in metres."""

    distance: float
    width: float
    height: float


@dataclass(frozen=True)
class BuiltPart:
    """One solid."""

    name: str
    line: str
    """Name in ``Aircraft.masses`` of the line that the part belongs to."""
    mass: float
    volume: float
    """In cubic metres."""
    centre: tuple[float, float, float]
    """Centre of gravity in metres from the nose, along x aft, y right, and z up."""


@dataclass(frozen=True)
class BuiltParts:
    """Solids that you can build."""

    parts: list[BuiltPart]
    _step: str = field(repr=False)

    @property
    def masses(self) -> dict[str, float]:
        """Kilograms for each line of ``Aircraft.masses`` that has parts."""
        masses: dict[str, float] = {}
        for part in self.parts:
            masses[part.line] = masses.get(part.line, 0.0) + part.mass
        return masses

    def write(self, path: str | PathLike[str]) -> None:
        """Writes every part as a solid to a STEP file, which CAD programs open."""
        Path(path).write_text(self._step, encoding="ascii")


@dataclass(frozen=True)
class SurfaceParts(BuiltParts):
    """A wing, a horizontal tail, a fin, or a V tail."""

    caps: list[CapSize]
    """At the root, at the tip, and at three places between them. The edges of a cap are
    straight from one place to the next."""
    web_thicknesses: list[float]
    """Of the web between each two places, laminate and core together."""
    ribs: int
    rib_spacing: float | None
    """``None`` for a surface without ribs."""


@dataclass(frozen=True)
class BodyParts(BuiltParts):
    """The body, the boom, and the landing gear."""

    equipment: list[BuiltPart]
    """The battery, the payload, the avionics, and the motors as plain boxes and cylinders.
    ``write`` includes them, and ``masses`` leaves them out."""


@dataclass(frozen=True)
class Built(BuiltParts):
    """An aircraft with real parts. ``write`` also includes its equipment."""

    aircraft: Aircraft
    """It meets every requirement. Its takeoff mass counts the parts, to within 0.1%."""
    wing: SurfaceParts
    tail: list[SurfaceParts]
    """The horizontal tail and then the fin, or the V tail."""
    body: BodyParts


@dataclass(frozen=True)
class Sketch:
    """An aircraft of a few numbers, from the range equation."""

    airspeed: float
    lift_to_drag: float
    battery_share: float
    """Mass of the battery divided by takeoff mass."""
    takeoff_mass: float | None
    """``None`` when the mission does not close."""


@dataclass(frozen=True)
class Trial:
    """One value of a dimension, and the aircraft sized around it."""

    value: float
    aircraft: Aircraft | None
    """``None`` where the search found no aircraft."""


@dataclass(frozen=True)
class Decision:
    """One dimension, tried at several values around the one before it."""

    name: str
    trials: list[Trial]
    """From the smallest value to the largest."""
    chosen: int
    """Place of the best aircraft in ``trials``."""

    @property
    def aircraft(self) -> Aircraft:
        """The best one."""
        return self.trials[self.chosen].aircraft


@dataclass(frozen=True)
class Steps:
    """How an aircraft came about."""

    closure: Sketch
    """The range equation with nothing but guesses."""
    airspeeds: list[Sketch]
    """The range equation with a drag estimate, at each airspeed that was tried."""
    first: Aircraft | NoAircraft | None
    """The first aircraft that the models worked out. It is ``None`` when no sketch closes,
    and the steps end there. Then start again from other guesses."""
    decisions: list[Decision]
    together: Aircraft | NoAircraft
    """What the optimizer finds when it solves everything together."""
    gap: float | None
    """How much heavier the last aircraft is than ``together``, as a share. With a score, how
    much higher the score of ``together`` is. It is ``None`` when either is missing."""

    @property
    def last(self) -> Aircraft | None:
        """The aircraft that the steps arrive at."""
        if self.decisions:
            return self.decisions[-1].aircraft
        return self.first if isinstance(self.first, Aircraft) else None


@dataclass(frozen=True)
class Correction:
    """Better numbers for one design. :meth:`Study.corrected` makes it."""

    study: Study
    """What the design was sized for."""
    concept: Concept
    design: Mapping[str, float]
    numbers: Mapping[str, float]
    source: str


_MOST_STARTS = 1000
"""More would take hours, and far more would run out of memory."""


@dataclass(frozen=True, kw_only=True)
class Study:
    """A mission, and how to size an aircraft for it.

    A search can take a minute or two, and Ctrl+C has no effect until it ends. Every method
    raises :class:`ValueError` when a number or a name in the study is not valid.
    """

    mission: Mission
    concepts: Sequence[Concept] = ()
    """What :meth:`solve` compares."""
    style: Style
    airfoil: Airfoil | None = None
    """Of the wing, used as it is. With ``None``, sizing chooses the camber and the thickness of a
    NACA four-digit airfoil."""
    avionics: Avionics
    battery_voltage: float
    """Of the full battery with no current, in volts."""
    rules: Rules = Rules()
    score: Score | None = None
    """What makes one aircraft better than another. ``None`` is the least takeoff mass."""
    fixed: Mapping[str, float] = field(default_factory=dict)
    """Numbers that sizing must keep, such as ``{"wing_span": 3.0}``. It finds the others
    around them. ``Aircraft.unknowns`` has all the names."""
    corrections: Sequence[Correction] = ()
    """Better numbers than the models have. :meth:`corrected` adds them."""
    starts: int = 16
    """Points from which to look for the best aircraft. More take longer, and are less likely
    to miss it."""

    def solve(self) -> Result:
        """Sizes every concept, and compares them."""
        concepts = list(self.concepts)
        if not concepts:
            raise ValueError("a study needs at least one concept")
        if not all(isinstance(concept.name, str) for concept in concepts):
            raise ValueError("the name of a concept must be text")
        names = {concept.name.strip() for concept in concepts}
        if "" in names or len(names) < len(concepts):
            raise ValueError("each concept needs a name of its own")
        entries = json.dumps([asdict(concept) for concept in concepts])
        result = json.loads(_native.compare(self._case(), entries, self._starts()))
        return Result(
            winner=result["winner"],
            ranked=[_contender(contender) for contender in result["ranked"]],
            failed=[
                Failure(
                    failure["name"], _requirements(failure["limiting"]), failure["flies_with"]
                )
                for failure in result["failed"]
            ],
        )

    def size(self, concept: Concept) -> Aircraft | NoAircraft:
        """Finds the best aircraft of one concept."""
        return sweep([self], concept)[0]

    def airfoils(self, concept: Concept, candidates: Sequence[Airfoil]) -> AirfoilResult:
        """Sizes one concept with each airfoil in turn, and ranks the airfoils.

        The order of airfoils that tie means little. Below a Reynolds number of 100,000 in
        cruise, the model does not know the order at all.
        """
        names = {_GENERIC, *(own.name for own in candidates)}
        if len(names) <= len(candidates):
            raise ValueError(f"each airfoil needs a name of its own, other than {_GENERIC!r}")
        inputs = json.dumps([own._input() for own in candidates])
        found = json.loads(
            _native.airfoils(self._case(), _concept(concept), inputs, self._starts())
        )
        return AirfoilResult(
            ranked=[
                RankedAirfoil(
                    name=own["airfoil"],
                    aircraft=_aircraft(own["aircraft"]),
                    merit=own["merit"],
                    behind=own["behind"],
                    points=[WingPoint(**point) for point in own["points"]],
                    ties=own["tie"] is not None,
                    **(own["tie"] or {}),
                )
                for own in found["ranked"]
            ],
            not_judged=dict(found["not_judged"]),
            failed={name: _requirements(limiting) for name, limiting in found["failed"]},
        )

    def custom_airfoil(
        self, concept: Concept, rivals: Sequence[Airfoil] = ()
    ) -> CustomAirfoil:
        """Looks for a better aircraft with small changes to the airfoil of the study.

        No point of the outline moves by more than 0.5% of the chord. The new shape also has
        to beat ``rivals``, such as the best of ``airfoils``, and the NACA four-digit airfoil.
        """
        start = self.airfoil
        if start is None:
            raise ValueError("the study needs an airfoil to start from")
        rival_inputs = json.dumps([own._input() for own in rivals])
        answer = json.loads(
            _native.custom_airfoil(
                self._case(), _concept(concept), rival_inputs, self._starts()
            )
        )
        found = answer["found"]
        return CustomAirfoil(
            airfoil=Airfoil(found["airfoil"], answer["outline"], start),
            aircraft=_aircraft(found["aircraft"]),
            merit=found["merit"],
            start_merit=found["start_merit"],
            merit_with_predicted_lift=found["merit_with_predicted_lift"],
            against=found["against"],
        )

    def evaluate(
        self, concept: Concept, design: Aircraft | Mapping[str, float]
    ) -> Aircraft:
        """Works one aircraft through the mission as it is, and changes none of its dimensions.

        It carries the payload of the mission over the distance of the mission. Where the
        score leaves one of them open, it keeps its own.

        ``design`` is an aircraft, or a value for each name in ``Aircraft.unknowns``. The
        requirements tell what the aircraft misses.
        """
        return _aircraft(
            json.loads(_native.evaluate(self._case(), _concept(concept), _design(design)))
        )

    def sensitivities(
        self, concept: Concept, aircraft: Aircraft
    ) -> list[Sensitivity] | None:
        """How much the takeoff mass or the score changes with each number that went in.

        ``aircraft`` must be the one that :meth:`size` gives. The largest change for 1% comes
        first. The result is ``None`` when the change is not smooth there.
        """
        found = json.loads(
            _native.sensitivities(self._case(), _concept(concept), _design(aircraft))
        )
        return None if found is None else [Sensitivity(**own) for own in found]

    def build(self, concept: Concept, aircraft: Aircraft) -> Built:
        """Turns an aircraft into parts, and sizes it again with their masses and with a skin
        and a web from stock.

        It repeats this until the takeoff mass or the score stays the same.
        """
        answer = json.loads(
            _native.build(self._case(), _concept(concept), _design(aircraft))
        )
        built, steps = answer["built"], answer["steps"]
        wing = _surface_parts(built["wing"], steps["wing"])
        tail = [_surface_parts(*own) for own in zip(built["tail"], steps["tail"])]
        body = BodyParts(
            _built_parts(built["body"]["parts"]),
            steps["body"],
            equipment=_built_parts(built["body"]["equipment"]),
        )
        return Built(
            [part for own in (wing, *tail, body) for part in own.parts],
            steps["aircraft"],
            aircraft=_aircraft(built["aircraft"]),
            wing=wing,
            tail=tail,
            body=body,
        )

    def steps(self, concept: Concept, guesses: Mapping[str, float] | None = None) -> Steps:
        """Arrives at an aircraft one decision at a time, and keeps a record of it.

        ``guesses`` replaces what the first sketch assumes, such as ``{"lift_to_drag": 15}``.
        To overrule a decision, put the number in ``fixed``.
        """
        given = json.dumps(dict(guesses or {}), allow_nan=False)
        found = json.loads(_native.walk(self._case(), _concept(concept), given, self._starts()))
        steps = found["steps"]
        return Steps(
            closure=Sketch(**steps["closure"]),
            airspeeds=[Sketch(**sketch) for sketch in steps["airspeeds"]],
            first=None if steps["first"] is None else _outcome(steps["first"]),
            decisions=[
                Decision(
                    decision["name"],
                    [
                        Trial(
                            trial["value"],
                            None if trial["aircraft"] is None else _aircraft(trial["aircraft"]),
                        )
                        for trial in decision["trials"]
                    ],
                    decision["chosen"],
                )
                for decision in steps["decisions"]
            ],
            together=_outcome(steps["together"]),
            gap=found["gap"],
        )

    def corrected(
        self,
        concept: Concept,
        design: Aircraft | Mapping[str, float],
        numbers: Mapping[str, float],
        source: str = "",
    ) -> Study:
        """The same study, with the models corrected by better numbers for one design.

        The keys of ``numbers`` are ``"drag"`` in cruise, ``"body drag"``, ``"stall lift"``,
        ``"energy"`` for the flight with the propeller at the speed that holds the airspeed, and
        any part of the mass list. ``"wing"`` stands for all the lines that start with that word.
        ``"wing bending stiffness"``, ``"wing twist stiffness"``, and ``"wing strength"`` are
        multiples of what the formulas give for the same parts without corrections.

        The models then agree exactly with the numbers of the last design. The designs before
        it tell how a correction changes with the dimensions, by a factor of 1.5 at most.
        """
        correction = Correction(
            study=replace(self, corrections=(), score=None),
            concept=concept,
            design=json.loads(_design(design)),
            numbers=dict(numbers),
            source=source,
        )
        return replace(self, corrections=(*self.corrections, correction))

    def refine(
        self,
        concept: Concept,
        numbers: Callable[[Study, list[Aircraft]], Sequence[Mapping[str, float]]],
        *,
        along: Sequence[str] = ("wing_span", "wing_chord", "wing_thickness", "airspeed"),
        rounds: int = 6,
        source: str = "",
    ) -> tuple[list[Aircraft | NoAircraft], Study]:
        """Sizes, corrects the models with better numbers, and sizes again, until the takeoff
        mass or the score stays the same.

        Each round calls ``numbers`` once, with the study as it is corrected so far and a list
        of aircraft. It returns better numbers for each of them, as :meth:`corrected` takes
        them. The last aircraft in the list is the one of the round. The others have a slightly
        different value of one dimension in ``along``. An empty dictionary leaves an aircraft
        out.

        The result is the aircraft of each round, and the corrected study. When the last two
        aircraft still differ, it raises a ``RuntimeError`` and corrects nothing.
        """
        if rounds < 2:
            raise ValueError("refine needs at least two rounds to see a change")
        study = self

        def answer(designs: str) -> str:
            nonlocal study
            aircraft = [study.evaluate(concept, design) for design in json.loads(designs)]
            better = [dict(own) for own in numbers(study, aircraft)]
            for own, found in zip(aircraft, better):
                study = study.corrected(concept, own, found, source)
            return f"[{','.join(_numbers(found, source) for found in better)}]"

        found = json.loads(
            _native.refine(
                self._case(), _concept(concept), self._starts(), rounds, list(along), answer
            )
        )
        outcomes = [_outcome(outcome) for outcome in found["rounds"]]
        if isinstance(outcomes[-1], Aircraft) and not found["settled"]:
            masses = ", ".join(f"{own.takeoff_mass:.4g} kg" for own in outcomes)
            raise RuntimeError(f"the aircraft still changes after {rounds} rounds: {masses}")
        return outcomes, study

    def _starts(self) -> int:
        if not isinstance(self.starts, int) or not 1 <= self.starts <= _MOST_STARTS:
            raise ValueError(f"a study needs a whole number of 1 to {_MOST_STARTS} starts")
        return self.starts

    def _case(self) -> tuple[str, Callable[..., float] | None]:
        """The study as the native module takes it: JSON, and the formula of the score."""
        brief, score = json.dumps(self._brief(), allow_nan=False), self.score
        if score is None:
            return brief, None
        return brief, lambda **flown: score.formula(Flown(**flown))

    def _brief(self) -> dict[str, Any]:
        mission = asdict(self.mission)
        mission["payload"] = {
            "mass": mission.pop("payload_mass"),
            "size": mission.pop("payload_size"),
        }
        rules = asdict(self.rules).items()
        score = self.score
        return {
            "mission": mission,
            "style": asdict(self.style),
            "airfoil": None if self.airfoil is None else self.airfoil._input(),
            "avionics": asdict(self.avionics),
            "battery_voltage": self.battery_voltage,
            "rules": {name: value for name, value in rules if value is not None},
            "fixed": dict(self.fixed),
            "open": [None, None] if score is None else [score.payload_mass, score.distance],
            "corrections": [
                {
                    "study": correction.study._brief(),
                    "concept": asdict(correction.concept),
                    "design": dict(correction.design),
                    "numbers": [list(correction.numbers.items()), correction.source],
                }
                for correction in self.corrections
            ],
        }


def sweep(studies: Sequence[Study], concept: Concept) -> list[Aircraft | NoAircraft]:
    """Sizes one aircraft for each study, such as studies with a longer and longer wing.

    Each search starts from the aircraft before it, which is faster than :meth:`Study.size`.
    So put the studies in an order in which the aircraft changes little by little. All of them
    use the largest ``starts`` among them.
    """
    if not studies:
        return []
    cases = [study._case() for study in studies]
    starts = max(study._starts() for study in studies)
    found = json.loads(_native.sweep(cases, _concept(concept), starts))
    return [_outcome(outcome) for outcome in found]


_GENERIC = "NACA four-digit"


def _concept(concept: Concept) -> str:
    return json.dumps(asdict(concept))


def _design(design: Aircraft | Mapping[str, float]) -> str:
    unknowns = design.unknowns if isinstance(design, Aircraft) else design
    return json.dumps(dict(unknowns), allow_nan=False)


def _numbers(numbers: Mapping[str, float], source: str) -> str:
    return json.dumps([list(numbers.items()), source], allow_nan=False)


def _outcome(outcome: dict) -> Aircraft | NoAircraft:
    if "Solved" in outcome:
        return _aircraft(outcome["Solved"])
    return NoAircraft(_requirements(outcome["DoesNotClose"]["limiting"]))


def _aircraft(aircraft: dict) -> Aircraft:
    return Aircraft(
        unknowns=aircraft["unknowns"],
        flown=Flown(**aircraft["flown"]),
        parts=[
            Part(
                item["name"],
                item["mass"],
                tuple(item["position"]),
                item["basis"].get("Sourced") if isinstance(item["basis"], dict) else None,
            )
            for item in aircraft["masses"]["items"]
        ],
        requirements=_requirements(aircraft["requirements"]),
        at_model_limit=aircraft["at_model_limit"],
        design=_namespace(aircraft["design"]),
        performance=_namespace(aircraft["performance"]),
        cruise=_namespace(aircraft["cruise"]),
        wing_flex=_namespace(aircraft["wing_flex"]),
    )


def _built_parts(parts: list[dict]) -> list[BuiltPart]:
    return [BuiltPart(**own | {"centre": tuple(own["centre"])}) for own in parts]


def _surface_parts(surface: dict, step: str) -> SurfaceParts:
    return SurfaceParts(
        _built_parts(surface["parts"]),
        step,
        caps=[CapSize(**own) for own in surface["caps"]],
        web_thicknesses=surface["web_thicknesses"],
        ribs=surface["ribs"],
        rib_spacing=surface["rib_spacing"],
    )


def _requirements(requirements: list[dict]) -> list[Requirement]:
    return [
        Requirement(own["name"], own["kind"].lower(), own["excess"], own["measure"].lower())
        for own in requirements
    ]


def _namespace(value: Any) -> Any:
    if isinstance(value, dict):
        return SimpleNamespace(**{name: _namespace(inner) for name, inner in value.items()})
    return value


def _contender(contender: dict) -> Contender:
    found = contender["sensitivities"]
    return Contender(
        name=contender["name"],
        aircraft=_aircraft(contender["aircraft"]),
        merit=Estimate(*map(float, contender["merit"])),
        behind=Estimate(*map(float, contender["behind"])),
        ties=contender["ties"],
        drivers=[
            Driver(name, float(low), float(high)) for name, low, high in contender["drivers"]
        ],
        sensitivities=None if found is None else [Sensitivity(**own) for own in found],
    )
