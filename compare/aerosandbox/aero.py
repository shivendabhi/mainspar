"""Lift, drag, trim, stability, and stall of an aircraft."""

import math
from dataclasses import dataclass
from typing import Any

import aerosandbox.numpy as np
import casadi as cas
import numpy as onp

import constants as c
from lattice import Lattice, sheet, strip_edge
from sections import FLAP_HINGE, MINIMUM_CONFIDENCE, lattice_slope, measured_share, section

WING_GRID = (4, 8)
TAIL_GRID = (2, 5)
FLAP_SPAN = 0.6
STEP = 0.02
"""Change in angle of attack for the neutral point."""
SHARPNESS = 60.0
SURFACE_DRAG = c.AERO["surface.drag"] * c.AERO["surface.section_drag"]
MAX_LIFT = c.AERO["max_lift.wing"] * c.AERO["max_lift.section"]


@dataclass
class Cruise:
    lift: Any
    drags: dict
    balance: Any
    """Where the lift acts, behind the nose."""
    neutral_point: Any


@dataclass
class Stall:
    lift: Any
    tail_lift: Any


def _reynolds(airspeed, chord):
    return airspeed * chord * c.DENSITY / c.VISCOSITY


def _flap_share(span):
    share = (FLAP_SPAN - span) * (WING_GRID[1] + 0.25) + 0.5
    return min(max(share, 0.0), 1.0)


def _wing_sheet(plane, flap_angle=None):
    def slope(span, x):
        value = plane.camber * lattice_slope(x, WING_GRID[0]) + plane.washout * span
        if flap_angle is not None and x > FLAP_HINGE:
            value = value - flap_angle * _flap_share(span)
        return value

    return sheet(plane.wing, WING_GRID, plane.wing_x, 0.0, slope)


def _tail_sheet(plane, tail_angle):
    return sheet(
        plane.tail,
        TAIL_GRID,
        plane.wing_x + plane.tail_arm,
        plane.tail_height,
        lambda span, x: -tail_angle,
        plane.tail_dihedral,
    )


def _part_drag_area(length, diameter, wetted_area, airspeed):
    friction = 0.455 * np.log10(_reynolds(airspeed, length)) ** -2.58
    slenderness = diameter / length
    return friction * (1 + 1.5 * slenderness**1.5 + 7 * slenderness**3) * wetted_area


def _body_drag_area(plane, airspeed):
    mean_perimeter, _, _ = c.body_shape(plane.body_length)
    perimeter = 2 * (c.BODY_WIDTH + c.BODY_HEIGHT) * mean_perimeter
    boom = (plane.boom_front + plane.boom_rear) / 2
    return _part_drag_area(
        plane.body_length,
        (c.BODY_WIDTH + c.BODY_HEIGHT) / 2,
        perimeter * plane.body_length,
        airspeed,
    ) + _part_drag_area(plane.boom_length, boom, np.pi * boom * plane.boom_length, airspeed)


def _upsetting_moment(plane):
    """Munk's moment of the body, for each radian and pascal."""
    _, mean_section, _ = c.body_shape(plane.body_length)
    return 2 * c.BODY_WIDTH * c.BODY_HEIGHT * mean_section * plane.body_length


def _section_drag(opti, camber, thickness_ratio, reynolds, lift):
    """Drag coefficients where the sections make a given lift."""
    guess = opti.debug.value(10 * lift - 100 * camber, opti.initial())
    angle = opti.variable(init_guess=guess, scale=1.0, lower_bound=-15, upper_bound=20)
    made, drag, confidence = section(camber, thickness_ratio, reynolds, angle)
    opti.subject_to([made == lift, confidence >= MINIMUM_CONFIDENCE])
    return drag


def cruise(opti, plane, airspeed, angle, tail_angle):
    wing_sheet, tail_sheet = _wing_sheet(plane), _tail_sheet(plane, tail_angle)
    lattice = Lattice([wing_sheet, tail_sheet])
    loads = lattice.loads(angle)
    pressure = 0.5 * c.DENSITY * airspeed**2

    strips = len(wing_sheet.chords)
    tail_strips = len(tail_sheet.chords)
    ones, zeros = np.ones(strips), np.zeros(tail_strips)
    coefficients = _section_drag(
        opti,
        np.concatenate([plane.camber * ones, zeros]),
        np.concatenate(
            [plane.wing.thickness_ratio * ones, plane.tail.thickness_ratio + zeros]
        ),
        _reynolds(airspeed, np.array(wing_sheet.chords + tail_sheet.chords)),
        loads.strip_lift,
    )
    drag_area = 2 * np.sum(coefficients * lattice.areas)
    if plane.fin is not None:
        reynolds = _reynolds(airspeed, plane.fin.mean_chord)
        _, fin_drag, _ = section(0.0, plane.fin.thickness_ratio, reynolds, 0.0)
        drag_area = drag_area + fin_drag * plane.fin.area
    surfaces = drag_area * pressure * SURFACE_DRAG
    body = _body_drag_area(plane, airspeed) * pressure * c.AERO["body.drag"]
    drags = {
        "induced drag": loads.drag * pressure,
        "surface drag": surfaces,
        "body drag": body,
        "fittings": (surfaces + body) * c.AERO["fittings.share"],
    }

    upset = _upsetting_moment(plane)
    more = lattice.loads(angle + STEP)
    return Cruise(
        lift=loads.lift * pressure,
        drags=drags,
        balance=-(loads.moment + upset * angle) / loads.lift,
        neutral_point=-(more.moment - loads.moment + upset * STEP) / (more.lift - loads.lift),
    )


def flap_gap_drag(surface_drag):
    return surface_drag * c.AERO["surface.flap_gap"]


def pod_drag(motor_mass, airspeed):
    diameter = motor_mass ** (1 / 3) * c.AERO["pod.diameter"]
    return 0.5 * c.DENSITY * airspeed**2 * np.pi / 4 * diameter**2 * c.AERO["pod.drag"]


def _peak(camber, thickness_ratio, reynolds, flapped):
    """Angle in whole degrees where one airfoil has its greatest lift."""
    angles = onp.arange(4.0, 25.0)
    ones = onp.ones(len(angles))
    lift, _, confidence = section(
        camber * ones, thickness_ratio * ones, reynolds * ones, angles, flapped
    )
    return angles[onp.argmax(onp.where(confidence >= MINIMUM_CONFIDENCE, lift, -onp.inf))]


def _max_lifts(opti, plane, flapped):
    """Greatest lift of the airfoil at the root, the middle, and the tip."""
    spans = (0.0, 0.5, 1.0)
    reynolds = _reynolds(c.STALL_SPEED, np.array([plane.wing.chord_at(s) for s in spans]))
    camber, thickness = plane.camber * np.ones(3), plane.wing.thickness_ratio * np.ones(3)
    shapes = (camber, thickness, reynolds)
    guess = [
        _peak(*station, flapped)
        for station in zip(*(opti.debug.value(x, opti.initial()) for x in shapes))
    ]
    angle = opti.variable(init_guess=np.array(guess), scale=1.0, lower_bound=4, upper_bound=24)
    lift, _, confidence = section(*shapes, angle, flapped)
    slope = cas.jtimes(lift, angle, np.ones(3))
    opti.subject_to([slope == 0, confidence >= MINIMUM_CONFIDENCE])
    factor = MAX_LIFT * (c.AERO["max_lift.flap"] if flapped else 1.0)
    return lift * measured_share(camber, thickness, reynolds) * factor


def _along(values, span):
    """A parabola through the values at the root, the middle, and the tip."""
    return (
        values[0] * (1 - span) * (1 - 2 * span)
        + values[1] * 4 * span * (1 - span)
        + values[2] * span * (2 * span - 1)
    )


def _lattice_flap(plane):
    """Flap angle in the lattice that adds as much lift as NeuralFoil says."""
    reynolds = _reynolds(c.STALL_SPEED, plane.wing.mean_chord)
    down, up = (
        section(plane.camber, plane.wing.thickness_ratio, reynolds, 5.0, flapped)[0]
        for flapped in (True, False)
    )
    hinge = math.acos(1 - 2 * FLAP_HINGE)
    return (down - up) / (2 * (math.pi - hinge + math.sin(hinge)))


def stall(opti, plane, flapped, balance):
    """The first strip that reaches the greatest lift of its airfoil sets the stall."""
    clean = _max_lifts(opti, plane, False)
    lowered = _max_lifts(opti, plane, True) if flapped else clean
    strips = WING_GRID[1]
    limits = []
    for j in range(strips):
        inner, outer = strip_edge(j, strips), strip_edge(j + 1, strips)
        middle = (inner + outer) / 2
        flap = (_flap_share(inner) + _flap_share(outer)) / 2
        limits.append(_along(clean, middle) * (1 - flap) + _along(lowered, middle) * flap)

    lattice = Lattice([_wing_sheet(plane, _lattice_flap(plane) if flapped else None)])
    angle = opti.variable(init_guess=0.15, scale=0.1, lower_bound=-0.2, upper_bound=0.6)
    loads = lattice.loads(angle)
    left = np.array(limits) - loads.strip_lift
    shares = np.exp(-SHARPNESS * left)
    opti.subject_to(np.sum(left * shares) / np.sum(shares) == 0)

    pressure = 0.5 * c.DENSITY * c.STALL_SPEED**2
    lift = loads.lift * pressure
    moment = (loads.moment + _upsetting_moment(plane) * angle) * pressure + lift * balance
    tail_lift = moment / (plane.wing_x + plane.tail_arm - balance)
    return Stall(lift=lift + tail_lift, tail_lift=tail_lift)
