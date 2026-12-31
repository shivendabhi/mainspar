"""Sizes one concept: the unknowns, the requirements, and the solve."""

from dataclasses import dataclass
from typing import Any

import aerosandbox as asb
import aerosandbox.numpy as np

import aero
import constants as c
import power
import structure
from surface import Surface

BOOM_TAPER = 0.6
WASHOUT = 0.035


@dataclass(frozen=True)
class Concept:
    flapped: bool = False
    motors: int = 1
    vee_tail: bool = False


CONCEPTS = {
    "plain wing, one motor": Concept(),
    "plain wing, two motors": Concept(motors=2),
    "flaps, one motor": Concept(flapped=True),
    "flaps, two motors": Concept(flapped=True, motors=2),
    "plain wing, one motor, V tail": Concept(vee_tail=True),
}

# Name: lowest, highest, usual range, and the unit of a variable that is not a ratio.
VARIABLES = {
    "airspeed": (10, 80, (30, 45), None),
    "angle": (-0.10, 0.20, (0.0, 0.06), 0.2),
    "tail_angle": (-0.20, 0.20, (-0.04, 0.02), 0.2),
    "cruise_shaft_speed": (100, 3000, (500, 1000), None),
    "climb_shaft_speed": (100, 3000, (600, 1200), None),
    "span": (0.8, 12, (2.0, 4.5), None),
    "chord": (0.08, 1.5, (0.20, 0.45), None),
    "taper": (0.4, 1.0, (0.45, 0.95), None),
    "thickness": (0.09, 0.18, (0.10, 0.16), None),
    "camber": (0.02, 0.05, (0.025, 0.045), 0.05),
    "skin": (0.00012, 0.0012, (0.00012, 0.00036), None),
    "wing_x": (0.15, 4.0, (0.45, 0.8), None),
    "tail_arm": (0.3, 6.0, (0.8, 1.5), None),
    "tail_span": (0.15, 4.0, (0.5, 1.0), None),
    "body_length": (0.3, 5.0, (0.8, 1.3), None),
    "boom_diameter": (0.01, 0.15, (0.02, 0.05), None),
    "motor_mass": (0.03, 2.0, (0.15, 0.5), None),
    "torque_constant": (0.003, 0.3, (0.015, 0.04), None),
    "propeller_diameter": (0.15, 1.0, (0.3, 0.5), None),
    "pitch_ratio": (0.4, 1.4, (0.6, 1.1), None),
    "battery_mass": (0.2, 60.0, (2.0, 7.0), None),
}


def variables(concept):
    """NeuralFoil does not know thin airfoils with a flap at their greatest lift."""
    if concept.flapped:
        return {**VARIABLES, "thickness": (0.12, 0.18, (0.13, 0.16), None)}
    return VARIABLES


@dataclass
class Plane:
    motors: int
    wing: Surface
    camber: Any
    wing_skin: Any
    wing_x: Any
    tail: Surface
    tail_dihedral: Any
    tail_height: float
    fin: Surface | None
    """A V tail has none."""
    tail_arm: Any
    body_length: Any
    boom_length: Any
    boom_front: Any
    boom_rear: Any
    motor_mass: Any
    torque_constant: Any
    propeller_diameter: Any
    pitch_ratio: Any
    battery_mass: Any
    washout: float = WASHOUT


def make_plane(concept, x):
    wing = Surface(x["span"], x["chord"], x["chord"] * x["taper"], x["thickness"])
    fin_area = wing.area * wing.span * c.FIN_VOLUME / x["tail_arm"]
    if concept.vee_tail:
        # The panels have the area of the horizontal tail and the fin together. Their
        # dihedral splits it between the two.
        level_area = x["tail_span"] ** 2 / 4
        tail_span = np.sqrt(4 * (level_area + fin_area))
        dihedral, fin = np.arctan(np.sqrt(fin_area / level_area)), None
        # The boom leaves the top of the body, so that the panels stay above the wake of the
        # wing. Panels that cross a wake line get a false thrust.
        tail_height = 0.0
    else:
        tail_span, dihedral = x["tail_span"], 0.0
        fin_chord = np.sqrt(fin_area / 1.5)
        fin = Surface(1.5 * fin_chord, fin_chord, fin_chord, 0.10)
        # The wing sits on the body, and the tail on a boom at mid height.
        tail_height = -c.BODY_HEIGHT / 2
    return Plane(
        motors=concept.motors,
        wing=wing,
        camber=x["camber"],
        wing_skin=x["skin"],
        wing_x=x["wing_x"],
        tail=Surface(tail_span, tail_span / 4, tail_span / 4, 0.10),
        tail_dihedral=dihedral,
        tail_height=tail_height,
        fin=fin,
        tail_arm=x["tail_arm"],
        body_length=x["body_length"],
        boom_length=x["wing_x"] + x["tail_arm"] - x["body_length"] + c.BOOM_OVERLAP,
        boom_front=x["boom_diameter"],
        boom_rear=x["boom_diameter"] * BOOM_TAPER,
        motor_mass=x["motor_mass"],
        torque_constant=x["torque_constant"],
        propeller_diameter=x["propeller_diameter"],
        pitch_ratio=x["pitch_ratio"],
        battery_mass=x["battery_mass"],
    )


def at_most(value, limit):
    """How far a value is above a positive limit, as a share of it."""
    return value / limit - 1


def at_least(value, limit):
    return 1 - value / limit


def _equipment(concept, plane):
    """Mass and position of everything but the airframe. The battery has no position yet."""
    motors_x = (
        c.NOSE_LENGTH / 2 if concept.motors == 1 else plane.wing_x - 0.4 * plane.wing.root_chord
    )
    avionics_x = plane.wing_x + (c.PAYLOAD_SIZE[0] + c.AVIONICS_LENGTH) / 2
    parts = {name: (mass, motors_x) for name, mass in power.masses(plane).items()}
    parts["payload"] = (c.PAYLOAD_MASS, plane.wing_x)
    parts["avionics"] = (c.AVIONICS_MASS, avionics_x)
    if concept.motors == 2:
        pods = 2 * plane.motor_mass * c.MATERIALS["allowance.motor_pods"]
        parts["motor pods"] = (pods, motors_x)
    if concept.flapped:
        servos = c.FLAP_MASS * c.MATERIALS["allowance.flap_hardware"]
        parts["flap servos"] = (servos, plane.wing_x)
    return parts


@dataclass
class Model:
    """Every quantity as an expression of the unknowns."""

    results: dict
    masses: dict
    excesses: dict
    """How far the aircraft misses each requirement. Zero or less meets it."""


def model(opti, concept, x):
    plane = make_plane(concept, x)
    airspeed = x["airspeed"]
    cruise = aero.cruise(opti, plane, airspeed, x["angle"], x["tail_angle"])
    if concept.flapped:
        cruise.drags["flap gaps"] = aero.flap_gap_drag(cruise.drags["surface drag"])
    if concept.motors == 2:
        cruise.drags["pods"] = 2 * aero.pod_drag(plane.motor_mass, airspeed)
    drag = sum(cruise.drags.values())
    takeoff_mass = cruise.lift / c.GRAVITY
    balance = cruise.balance

    parts = {**structure.items(plane, takeoff_mass, airspeed), **_equipment(concept, plane)}
    masses = {name: mass for name, (mass, _) in parts.items()}
    total = sum(masses.values())
    moment = sum(mass * at for name, (mass, at) in parts.items() if name != "battery")
    battery_x = (total * balance - moment) / plane.battery_mass

    stall = aero.stall(opti, plane, concept.flapped, balance)
    _, tail_pressure = structure.limit_loads(plane.wing, takeoff_mass, airspeed)
    # The lift of a panel leans, and it meets less of a change in angle of attack.
    lifting_area = plane.tail.area * np.cos(plane.tail_dihedral)
    level_area = lifting_area * np.cos(plane.tail_dihedral)
    greatest_tail_lift = (
        lifting_area * 0.5 * c.DENSITY * c.STALL_SPEED**2 * c.TAIL_MAX_LIFT
    )
    volume = level_area * plane.tail_arm / (plane.wing.area * plane.wing.mean_chord)

    level = power.operate(opti, plane, airspeed, x["cruise_shaft_speed"])
    climb = power.operate(opti, plane, airspeed, x["climb_shaft_speed"])
    cruise_time = c.DISTANCE / (airspeed - c.HEADWIND)
    climb_time = c.CLIMB_HEIGHT / c.CLIMB_RATE
    energy = (
        (level.chemical_power + c.AVIONICS_POWER) * cruise_time
        + (climb.chemical_power - level.chemical_power) * climb_time
    )

    twist = structure.fastest_tip_twist(plane, takeoff_mass, airspeed)

    half_payload = c.PAYLOAD_SIZE[0] / 2
    half_battery = power.battery_length(plane) / 2
    static_margin = (cruise.neutral_point - balance) / plane.wing.mean_chord
    slowest = c.DISTANCE / c.TIME_LIMIT + c.HEADWIND
    # The fin has a larger chord than the horizontal tail in some designs, and a V tail has none.
    chord = plane.tail.root_chord
    if plane.fin is not None:
        chord = np.maximum(chord, plane.fin.root_chord)
    tail_front = plane.tail_arm - chord / 4
    excesses = {
        "stall speed": at_least(stall.lift, cruise.lift),
        "arrival in time": at_least(airspeed, slowest),
        "climb rate": at_least(climb.thrust, drag + cruise.lift * c.CLIMB_RATE / airspeed),
        "battery energy": at_most(energy, power.stored_energy(plane) * (1 - c.BATTERY_RESERVE)),
        "battery behind the nose": half_battery + c.NOSE_LENGTH - battery_x,
        "battery in front of the payload": battery_x + half_battery - plane.wing_x + half_payload,
        "body length": plane.wing_x + half_payload + c.CONE_LENGTH - plane.body_length,
        "tail behind the body": plane.body_length - plane.wing_x - tail_front,
        "tail behind the wing": 0.75 * plane.wing.root_chord - tail_front,
        "tail span": at_most(plane.tail.span, plane.wing.span),
        "takeoff mass adds up": at_most(total, takeoff_mass),
        "static margin": c.STATIC_MARGIN - static_margin,
        "tail size": at_least(volume, c.TAIL_VOLUME),
        "boom stiffness": at_most(
            structure.boom_slope(plane, tail_pressure * lifting_area), c.BOOM_SLOPE
        ),
        "wing twist": at_most(np.sqrt(twist**2 + 1e-12), c.WING_TWIST),
        "twist-off speed": at_least(
            structure.twist_off_airspeed(plane), airspeed * c.SPEED_MARGIN * c.TWIST_OFF_MARGIN
        ),
        "tail lift at the stall": at_most(stall.tail_lift, greatest_tail_lift),
        "tail download at the stall": at_most(-stall.tail_lift, greatest_tail_lift),
        "thrust in cruise": at_least(level.thrust, drag),
        "climb before arrival": at_most((airspeed - c.HEADWIND) * climb_time, c.DISTANCE),
        "headwind": at_most(c.HEADWIND, airspeed),
        "cruise above the stall": at_least(airspeed, c.STALL_MARGIN * c.STALL_SPEED),
    }
    if concept.motors == 1:
        excesses["propeller around the body"] = at_least(
            plane.propeller_diameter, c.PROPELLER_TO_BODY * (c.BODY_WIDTH + c.BODY_HEIGHT) / 2
        )
    for phase, point in {"in cruise": level, "in the climb": climb}.items():
        for name, (value, limit) in point.limits.items():
            excesses[f"{name} {phase}"] = at_most(value, limit)
    return Model(
        results={
            "takeoff mass": takeoff_mass,
            "mass": total,
            "drag": drag,
            **{name: cruise.drags[name] for name in ("induced drag", "surface drag", "body drag")},
            "stall lift": stall.lift,
            "cruise thrust": level.thrust,
            "cruise power": level.chemical_power,
            "climb power": climb.chemical_power,
        },
        masses=masses,
        excesses=excesses,
    )


def size(concept, start):
    """The lightest aircraft that a search from one start finds, or `None`.

    Returns its takeoff mass and unknowns.
    """
    opti = asb.Opti()
    x = {}
    for name, (low, high, _, unit) in variables(concept).items():
        x[name] = opti.variable(
            init_guess=start[name],
            scale=unit or start[name],
            log_transform=unit is None,
            lower_bound=low,
            upper_bound=high,
        )
    aircraft = model(opti, concept, x)
    opti.subject_to([excess <= 0 for excess in aircraft.excesses.values()])
    takeoff_mass = aircraft.results["takeoff mass"]
    opti.minimize(np.log(takeoff_mass))
    try:
        # Exact second derivatives need fewer steps, but take three times as long.
        solution = opti.solve(
            verbose=False,
            max_iter=150,
            options={
                "ipopt.hessian_approximation": "limited-memory",
                # With the usual tolerance, it circles around some answers and never stops.
                "ipopt.tol": 1e-4,
                "ipopt.constr_viol_tol": 1e-6,
            },
        )
    except RuntimeError:
        return None
    return solution(takeoff_mass), solution(x)


def _halton(index, base):
    value, digit = 0.0, 1.0
    while index:
        digit /= base
        value += digit * (index % base)
        index //= base
    return value


_PRIMES = (2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73, 79, 83)


def starts(concept, count):
    """The points of mainspar, each with little camber and with much."""
    points = []
    for index in range(101, 101 + count):
        point = {}
        for base, (name, (_, _, (low, high), unit)) in zip(_PRIMES, variables(concept).items()):
            share = _halton(index, base)
            if unit is None:
                point[name] = low * (high / low) ** share
            else:
                point[name] = low + (high - low) * share
        points += [{**point, "camber": camber} for camber in VARIABLES["camber"][2]]
    return points


def evaluate(concept, unknowns):
    """The model at one fixed design, as numbers."""
    opti = asb.Opti()
    x = {name: opti.parameter(value) for name, value in unknowns.items()}
    aircraft = model(opti, concept, x)
    opti.minimize(0)
    solution = opti.solve(verbose=False)
    return solution(aircraft.results), solution(aircraft.masses), solution(aircraft.excesses)
