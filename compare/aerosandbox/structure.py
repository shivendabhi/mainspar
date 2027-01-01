"""Loads and masses of an airframe with moulded shells."""

import aerosandbox.numpy as np
import numpy as onp

import constants as c
from constants import MATERIALS as M
from sections import MOMENT_PER_CAMBER, camber_line
from surface import Surface

STATIONS = 40
DEPTH_RATIO = 0.85
AIRFOIL_FULLNESS = 0.68508
# Second moment of area of the skin around the chord line, for a chord, an airfoil thickness,
# and a skin thickness of one.
SKIN_SECOND_MOMENT = 0.275387
# Outline of an airfoil that is 12% thick, for a chord of one.
OUTLINE = 2.0393
# How far the lift acts in front of the line that the wing twists around, in chords.
LIFT_ARM = 0.15
# How much further out the caps run than the bending moment asks for, in widths of
# the skin. This one covers the whole chord.
CAP_OVERLAP = 0.15
# Where the airfoil is thickest, which is where the spar is, and places all along the skin.
SPAR_PLACE = 0.3
SKIN_PLACES = (onp.arange(40) + 0.5) / 40
GLUE = M["allowance.glue"]
AS_BUILT = M["allowance.as_built"]
# Stress at which the skin and the web wrinkle on their foam.
WRINKLING_STRESS = M["foam.wrinkling_factor"] * onp.cbrt(
    M["carbon_laminate.modulus"] * M["foam.modulus"] * M["foam.shear_modulus"]
)
SKIN_STRESS = min(M["carbon_laminate.strength"], WRINKLING_STRESS)
WEB_STRESS = min(M["carbon_laminate.shear_strength_45"], WRINKLING_STRESS)


def _fabric(name):
    return M[name] * (1 + M["practice.resin_ratio"])


def _lift_slope(wing):
    aspect_ratio = wing.span / wing.mean_chord
    return 2 * np.pi * aspect_ratio / (aspect_ratio + 2)


def limit_loads(wing, takeoff_mass, airspeed):
    """Lift of the wing, and load on each square metre of tail."""
    weight = takeoff_mass * c.GRAVITY
    fastest = airspeed * c.SPEED_MARGIN
    loading = weight / wing.area
    lift_slope = _lift_slope(wing)
    mass_ratio = 2 * loading / (wing.mean_chord * lift_slope * c.DENSITY * c.GRAVITY)
    alleviation = 0.88 * mass_ratio / (mass_ratio + 5.3)
    gust = 1 + alleviation * lift_slope * fastest * c.GUST_SPEED * c.DENSITY / (2 * loading)
    greatest = 0.5 * c.DENSITY * fastest**2 * wing.area * c.WING_MAX_LIFT
    lift = np.minimum(weight * np.maximum(c.MANOEUVRE_FACTOR, gust), greatest)
    return lift, lift / (wing.area * c.WING_MAX_LIFT) * c.TAIL_MAX_LIFT


def _ellipse_area(x):
    return (x * onp.sqrt(1 - x**2) + onp.arcsin(x)) / 2 / (onp.pi / 4)


def _schrenk_strips(surface, load):
    """Lift of each strip of one side, by Schrenk's method."""
    x = onp.linspace(0, 1, STATIONS + 1)
    chord_share = surface.chord_at((x[1:] + x[:-1]) / 2) / surface.mean_chord / STATIONS
    return (chord_share + onp.diff(_ellipse_area(x))) * load / 4


def _twist(wing, skin):
    """Chord in the middle of each strip, and a matrix that turns torques into angles there."""
    chord = wing.chord_at((onp.arange(STATIONS) + 0.5) / STATIONS)
    tube = AIRFOIL_FULLNESS * wing.thickness_ratio
    per_chord = 4 * tube**2 / OUTLINE * skin * M["carbon_laminate.shear_modulus"]
    half = wing.span / 4 / STATIONS / (per_chord * chord**3)
    # A torque on strip j turns every strip up to j by all of its length, and itself by the
    # inner half.
    before = onp.tril(onp.ones((STATIONS, STATIONS)), -1)

    def angles(torque):
        beyond = before.T @ torque
        inner = (beyond + 0.75 * torque) * half
        outer = (beyond + 0.25 * torque) * half
        return before @ (inner + outer) + inner

    return chord, angles


def fastest_tip_twist(plane, takeoff_mass, airspeed):
    """Angle that the air turns the wing tips through at the highest airspeed, nose up."""
    wing = plane.wing
    chord, angles = _twist(wing, plane.wing_skin)
    strip = wing.span / 2 / STATIONS
    lift = _schrenk_strips(wing, takeoff_mass * c.GRAVITY)

    def level_flight(pressure):
        camber = pressure * plane.camber * MOMENT_PER_CAMBER * chord**2 * strip
        return angles(camber + lift * chord * LIFT_ARM)

    cruise = 0.5 * c.DENSITY * airspeed**2
    fastest = cruise * c.SPEED_MARGIN**2
    without = level_flight(fastest)
    twist = without
    for _ in range(5):
        # The shape is not that of cruise, which moves some of the lift.
        turned = twist - level_flight(cruise)
        mean = np.sum(turned * chord) / np.sum(chord)
        added = fastest * _lift_slope(wing) * strip * LIFT_ARM * chord**2 * (turned - mean)
        twist = without + angles(added)
    return twist[STATIONS - 1]


def twist_off_airspeed(plane):
    """Airspeed at which the lift that comes with a twist is enough to hold the twist."""
    wing = plane.wing
    chord, angles = _twist(wing, plane.wing_skin)
    torque = _lift_slope(wing) * wing.span / 2 / STATIONS * LIFT_ARM * chord**2
    shape = onp.ones(STATIONS)
    for _ in range(3):
        following = angles(torque * shape)
        pressure = np.sum(torque * shape**2) / np.sum(torque * shape * following)
        shape = following * pressure
    return np.sqrt(2 * pressure / c.DENSITY)


def _skin_reach(camber, thickness_ratio):
    """How far the upper skin gets from the line that the section bends around, in thicknesses. The
    line goes through the spar, at the angle at which the skin does not bend the wing sideways."""
    x = SKIN_PLACES
    half = 5 * (
        0.2969 * onp.sqrt(x) + x * (-0.1260 + x * (-0.3516 + x * (0.2843 - 0.1015 * x)))
    )
    behind = x - SPAR_PLACE
    rise = camber_line(x) - camber_line(onp.array([SPAR_PLACE]))
    above = rise - behind * onp.sum(rise * behind) / onp.sum(behind**2)
    return np.maximum(0.5, np.max(camber / thickness_ratio * above + half))


def _spar_mass(surface, skin, load, max_deflection, camber):
    """Two carbon caps and a web, on both sides. The caps bend together with the skin."""
    length = surface.span / 2
    x = onp.linspace(0, 1, STATIONS + 1)
    step = 1 / STATIONS
    # Shear and moment from the tip to the root.
    strips = _schrenk_strips(surface, load)
    beyond = onp.triu(onp.ones((STATIONS, STATIONS)))
    shear = np.concatenate([beyond @ strips, np.zeros(1)])
    moment = np.concatenate(
        [beyond @ ((shear[1:] + strips / 2) * length * step), np.zeros(1)]
    )

    def integrate(values):
        return np.sum(values[1:] + values[:-1]) / 2 * length * step

    chord = surface.chord_at(x)
    thickness = chord * surface.thickness_ratio
    depth = thickness * DEPTH_RATIO
    per_cap_area = depth**2 / 2 * M["carbon_caps.modulus"]
    # The part that strains to its limit first sets the stiffness.
    per_moment = depth / 2 * M["carbon_caps.modulus"] / M["carbon_caps.strength"]
    skin_stiffness = 0.0
    if skin is not None:
        modulus = M["carbon_laminate.modulus"]
        reach = _skin_reach(camber, surface.thickness_ratio)
        skin_stiffness = SKIN_SECOND_MOMENT * chord * thickness**2 * skin * modulus
        per_moment = np.maximum(per_moment, thickness * reach * modulus / SKIN_STRESS)
    overlap = CAP_OVERLAP if skin is not None else 0.0
    least = (moment + shear * overlap * chord) * c.SAFETY_FACTOR * per_moment
    caps = np.maximum((least - skin_stiffness) / per_cap_area, M["practice.cap_area"])
    if max_deflection is not None:
        stiffness = caps * per_cap_area + skin_stiffness
        deflection = integrate(moment / stiffness * length * (1 - x))
        stiffening = np.maximum(1.0, deflection / (length * max_deflection))
        caps = (stiffness * stiffening - skin_stiffness) / per_cap_area
    web = np.maximum(
        shear * c.SAFETY_FACTOR / depth / WEB_STRESS,
        M["practice.web_laminate"],
    )
    cap_mass = integrate(caps) * M["carbon_caps.density"] * 2
    return 2 * (cap_mass + integrate(web * depth) * M["carbon_laminate.density"])


def _surface_parts(name, surface, skin, load, max_deflection, camber):
    """Each part as its mass, and how far it is behind the quarter chord in mean chords."""
    spar = _spar_mass(surface, skin, load, max_deflection, camber)
    alone = _spar_mass(surface, None, load, max_deflection, camber)
    root, tip = surface.root_chord, surface.tip_chord
    section_area = (
        (root**2 + root * tip + tip**2) / 3 * surface.thickness_ratio * AIRFOIL_FULLNESS
    )
    wetted_area = surface.area * (1.977 + 0.52 * surface.thickness_ratio)
    closeouts = 2 * M["practice.edge_stick_area"] * M["spruce.density"]
    parts = {
        "spar": (spar, 0.0),
        # The skin is cut at a joint, so the joint carries what a spar without skin does.
        "joints": (alone * M["practice.spar_joints"], 0.0),
        "foam core": (section_area * surface.span * M["foam.density"], 0.17),
        "skin": (wetted_area * skin * M["carbon_laminate.density"], 0.25),
        "hinge closeouts": (surface.span * closeouts, 0.25),
    }
    return {f"{name} {part}": value for part, value in parts.items()}


def _finish(name, parts, position):
    """Adds the glue, and puts every part in its place. Returns mass and position."""
    total = sum(mass for mass, _ in parts.values())
    centre = sum(mass * x for mass, x in parts.values()) / total
    parts = {**parts, f"{name} glue": (total * GLUE, centre)}
    return {key: (mass * AS_BUILT, position(x)) for key, (mass, x) in parts.items()}


def _surface_items(
    name, surface, skin, load, quarter_chord, max_deflection=None, camber=0.0
):
    parts = _surface_parts(name, surface, skin, load, max_deflection, camber)
    return _finish(name, parts, lambda x: quarter_chord + x * surface.mean_chord)


def _body_items(plane, lift):
    """For the limit load on the wing. No design has a landing gear."""
    a, b = c.BODY_WIDTH / 2, c.BODY_HEIGHT / 2
    mean_perimeter, mean_section, centre = c.body_shape(plane.body_length)
    perimeter = np.pi * (3 * (a + b) - np.sqrt((3 * a + b) * (a + 3 * b))) * mean_perimeter
    shell = perimeter * plane.body_length * _fabric("practice.shell_body_fabric")
    stock = M["practice.shell_body_plate"]
    plate = M["plywood.density"] * stock
    # A plate that rests on both sides of the body and takes the load along its centre line.
    bent = np.sqrt(1.5 * lift * c.SAFETY_FACTOR / M["plywood.strength"])
    mounts = np.maximum(bent, stock) + stock
    formers = plane.body_length / M["practice.frame_spacing"] + 1
    parts = {
        "body shell": (shell, centre),
        "body joints": (shell * M["practice.shell_joints"], centre),
        "body formers": (np.pi * a * b * mean_section * formers * plate * 0.6, centre),
        "body wing and gear mounts": (
            c.BODY_WIDTH**2 * mounts * M["plywood.density"],
            plane.wing_x,
        ),
    }
    return _finish("body", parts, lambda x: x)


def _boom_wall(plane, load):
    """For the ultimate load at the rear end."""
    area = np.pi / 4 * plane.boom_front**2
    needed = load * plane.boom_length / (area * M["wrapped_carbon.strength"])
    return np.maximum(needed, M["practice.wrapped_tube_wall"])


def boom_slope(plane, tail_load):
    """Angle that the boom bends through at the tail, under the limit load."""
    wall = _boom_wall(plane, tail_load * c.SAFETY_FACTOR)
    radius = (plane.boom_front + plane.boom_rear) / 4
    inertia = np.pi * radius**3 * wall
    return tail_load * plane.boom_length**2 / (2 * M["wrapped_carbon.modulus"] * inertia)


def items(plane, takeoff_mass, airspeed):
    """Mass and position of every part of the airframe."""
    lift, tail_pressure = limit_loads(plane.wing, takeoff_mass, airspeed)
    tail_x = plane.wing_x + plane.tail_arm
    skin = M["practice.shell_skin"]
    name = "tail" if plane.fin is None else "horizontal tail"
    tail = _surface_items(name, plane.tail, skin, tail_pressure * plane.tail.area, tail_x)
    tail_area = plane.tail.area
    if plane.fin is not None:
        # A fin is half of a surface with twice its span.
        both_fins = Surface(
            2 * plane.fin.span, plane.fin.root_chord, plane.fin.tip_chord, plane.fin.thickness_ratio
        )
        fin_load = tail_pressure * both_fins.area
        fins = _surface_items("vertical tail", both_fins, skin, fin_load, tail_x)
        tail.update({key: (mass / 2, x) for key, (mass, x) in fins.items()})
        tail_area = np.maximum(tail_area, plane.fin.area)
    tail_mass = sum(mass for mass, _ in tail.values())
    in_flight = tail_pressure * tail_area
    landing = tail_mass * c.LANDING_FACTOR * c.GRAVITY
    wall = _boom_wall(plane, np.maximum(in_flight, landing) * c.SAFETY_FACTOR)
    perimeter = np.pi * (plane.boom_front + plane.boom_rear) / 2
    boom = perimeter * plane.boom_length * wall * M["wrapped_carbon.density"]
    return {
        **_surface_items(
            "wing",
            plane.wing,
            plane.wing_skin,
            lift,
            plane.wing_x,
            c.MAX_TIP_DEFLECTION,
            plane.camber,
        ),
        **tail,
        **_body_items(plane, lift),
        "boom": (boom, tail_x - plane.boom_length / 2),
    }
