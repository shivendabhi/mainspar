"""Thrust, current, and energy use of the propellers, motors, controllers, and battery."""

from dataclasses import dataclass
from typing import Any

import aerosandbox.numpy as np
import numpy as onp

import constants as c
from sections import MINIMUM_CONFIDENCE, section

BLADES = 2
STRIPS = 12
HUB = 0.15
PLATE_DRAG = 1.29
BLADE_CAMBER, BLADE_THICKNESS = 0.04, 0.08
ANGLES = onp.arange(-90.0, 91.0)
REYNOLDS = 2e4 * 2 ** (onp.arange(13) / 2)
CELL_LENGTH = 0.07
JOULES_PER_WATT_HOUR = 3600.0


def _fit(group, x):
    return c.POWER[f"{group}.coefficient"] * x ** c.POWER[f"{group}.exponent"]


def _viterna(angle, start, lift, drag):
    """The flat plate curve through one point of the airfoil's own curve."""
    sin, cos = onp.sin(onp.radians(start)), onp.cos(onp.radians(start))
    lift_factor = (lift - PLATE_DRAG * sin * cos) * sin / cos**2
    drag_factor = (drag - PLATE_DRAG * sin**2) / cos
    s, k = onp.sin(onp.radians(angle)), onp.cos(onp.radians(angle))
    return PLATE_DRAG * s * k + lift_factor * k**2 / s, PLATE_DRAG * s**2 + drag_factor * abs(k)


def _polar_column(reynolds):
    known = onp.arange(-10.0, 21.0)
    ones = onp.ones(len(known))
    lift, drag, confidence = section(
        BLADE_CAMBER * ones, BLADE_THICKNESS * ones, reynolds * ones, known
    )
    trusted = confidence >= MINIMUM_CONFIDENCE
    first = last = int(onp.flatnonzero(known == 4)[0])
    while first > 0 and trusted[first - 1]:
        first -= 1
    while last < len(known) - 1 and trusted[last + 1]:
        last += 1
    points = []
    for angle in ANGLES:
        end = first if angle < known[first] else last
        if known[first] <= angle <= known[last]:
            i = int(angle - known[0])
            points.append((lift[i], drag[i]))
        else:
            points.append(_viterna(angle, known[end], lift[end], drag[end]))
    return points


_TABLE = onp.array([_polar_column(reynolds) for reynolds in REYNOLDS])


def _polar(angle, reynolds):
    """Lift and drag of the blade airfoil, at an angle in radians."""
    where = np.stack([np.degrees(angle), np.log(reynolds)], axis=1)
    return [
        np.interpn((ANGLES, onp.log(REYNOLDS)), _TABLE[:, :, i].T, where, "bspline", False, None)
        for i in (0, 1)
    ]


def _rotor(opti, diameter, pitch_ratio, airspeed, shaft_speed):
    """Thrust and torque of one propeller, by the method of Ning."""
    along = onp.pi / 2 * (onp.arange(STRIPS) + 0.5) / STRIPS
    fraction = HUB + (1 - HUB) * onp.sin(along)
    radius = diameter / 2
    width = radius * (1 - HUB) * onp.cos(along) * onp.pi / 2 / STRIPS
    chord_ratio = onp.interp(fraction, *zip(*c.BLADE_STATIONS))
    distance, chord = radius * fraction, radius * chord_ratio
    sweep = shaft_speed * distance
    twist = np.arctan(pitch_ratio / (onp.pi * fraction))
    solidity = BLADES * chord_ratio / (2 * onp.pi * fraction)
    speed_ratio = airspeed / sweep
    reynolds = np.sqrt(airspeed**2 + sweep**2) * chord * c.DENSITY / c.VISCOSITY

    # A little more than the angle of the air without the propeller.
    guess = onp.arctan(opti.debug.value(speed_ratio, opti.initial())) + 0.03
    flow = opti.variable(init_guess=guess, scale=0.1, lower_bound=1e-3, upper_bound=1.57)
    sin, cos = np.sin(flow), np.cos(flow)
    lift, drag = _polar(twist - flow, reynolds)
    axial, around = lift * cos - drag * sin, lift * sin + drag * cos

    def edge(gap):
        return 2 / onp.pi * np.arccos(np.exp(-0.5 * BLADES * gap / sin))

    loss = edge((1 - fraction) / fraction) * edge((fraction - HUB) / HUB)
    opti.subject_to(
        4 * loss * sin * (sin - speed_ratio * cos)
        == (axial + speed_ratio * around) * solidity
    )
    reach = 4 * loss * sin
    speed = sweep * reach / (reach * cos + around * solidity)
    load = 0.5 * BLADES * c.DENSITY * speed**2 * chord * width
    return np.sum(load * axial), np.sum(load * around * distance)


@dataclass
class Point:
    """The power system at one airspeed and shaft speed."""

    thrust: Any
    chemical_power: Any
    limits: dict
    """Each value with its limit."""


def greatest_current(plane):
    return _fit("greatest_torque", plane.motor_mass) / plane.torque_constant


def operate(opti, plane, airspeed, shaft_speed):
    thrust, torque = _rotor(
        opti, plane.propeller_diameter, plane.pitch_ratio, airspeed, shaft_speed
    )
    torque = torque * c.POWER["propeller.torque"]
    constant = plane.torque_constant
    resistance = (constant / _fit("motor_constant", plane.motor_mass)) ** 2
    current = (torque + _fit("no_load_torque", plane.motor_mass)) / constant
    voltage = constant * shaft_speed + current * resistance
    power = voltage * current * plane.motors / c.POWER["controller.efficiency"]

    # Current from the battery, with its internal resistance.
    open_voltage = c.BATTERY_VOLTAGE * c.POWER["battery.open_voltage_share"]
    pack_resistance = open_voltage**2 * c.POWER["battery.resistance_factor"] / plane.battery_mass
    guess = opti.debug.value(power / open_voltage, opti.initial())
    drawn = opti.variable(init_guess=max(guess, 1.0), scale=10.0, lower_bound=0.1)
    opti.subject_to((open_voltage - drawn * pack_resistance) * drawn / power == 1)
    capacity = plane.battery_mass * c.POWER["battery.energy_per_mass"] / open_voltage
    return Point(
        thrust=thrust * plane.motors,
        chemical_power=open_voltage * drawn,
        limits={
            "motor voltage": (voltage, power / drawn),
            "motor current": (current, greatest_current(plane)),
            "battery current": (drawn, capacity * c.POWER["battery.discharge_rate"]),
            "propeller tip speed": (plane.propeller_diameter * shaft_speed / 2, c.TIP_SPEED),
        },
    )


def masses(plane):
    return {
        "motors": plane.motor_mass * plane.motors,
        "propellers": _fit("propeller_mass", plane.propeller_diameter) * plane.motors,
        "speed controllers": _fit("controller_mass", greatest_current(plane)) * plane.motors,
        "battery": plane.battery_mass,
    }


def stored_energy(plane):
    return plane.battery_mass * c.POWER["battery.energy_per_mass"] * JOULES_PER_WATT_HOUR


def battery_length(plane):
    filled = plane.battery_mass / c.POWER["battery.density"]
    return np.maximum(filled / (c.PAYLOAD_SIZE[1] * c.PAYLOAD_SIZE[2]), CELL_LENGTH)
