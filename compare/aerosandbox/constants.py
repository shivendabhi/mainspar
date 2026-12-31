"""The numbers that both tools share, read from the data files of mainspar."""

import math
import tomllib
from pathlib import Path

DATA = Path(__file__).parents[2] / "data"
GRAVITY = 9.80665


def _read(name):
    """The value of every constant, by its dotted name."""
    with open(DATA / name, "rb") as file:
        groups = tomllib.load(file)
    return {
        f"{group}.{key}": entry["value"]
        for group, entries in groups.items()
        for key, entry in entries.items()
    }


AERO = _read("aerodynamics.toml")
POWER = _read("power.toml")
MATERIALS = _read("materials.toml")
with open(DATA / "propellers.toml", "rb") as file:
    BLADE_STATIONS = tomllib.load(file)["mean_blade"]["stations"]

# The brief of `examples/common/mod.rs`.
PAYLOAD_MASS = 2.0
PAYLOAD_SIZE = (0.3, 0.12, 0.12)
DISTANCE = 100e3
TIME_LIMIT = 3600.0
HEADWIND = 5.0
STALL_SPEED = 12.0
CLIMB_RATE = 2.0
CLIMB_HEIGHT = 120.0
BATTERY_RESERVE = 0.2
AVIONICS_MASS = 0.35
AVIONICS_POWER = 10.0
FLAP_MASS = 0.08
BATTERY_VOLTAGE = 25.2

# The defaults of `Rules` in `src/mission.rs`.
STATIC_MARGIN = 0.05
MANOEUVRE_FACTOR = 3.8
GUST_SPEED = 9.0
SAFETY_FACTOR = 1.5
LANDING_FACTOR = 4.0
STALL_MARGIN = 1.3
SPEED_MARGIN = 1.25
WING_TWIST = 0.035
TWIST_OFF_MARGIN = 1.2
TAIL_VOLUME = 0.5
FIN_VOLUME = 0.04
BOOM_SLOPE = 0.02
TAIL_MAX_LIFT = 0.8
WING_MAX_LIFT = 1.5
MAX_TIP_DEFLECTION = 0.15
PROPELLER_TO_BODY = 2.0
TAIL_CONE = 2.0
TIP_SPEED = 170.0

# Standard air at sea level.
_TEMPERATURE = 288.15
DENSITY = 101_325.0 / (287.053 * _TEMPERATURE)
VISCOSITY = 1.458e-6 * _TEMPERATURE**1.5 / (_TEMPERATURE + 110.4)

# The body is an ellipse around the payload, with 1 cm to spare on every side. The mainspar body
# grows where the motor or the boom needs more room. In these designs neither does.
BODY_WIDTH, BODY_HEIGHT = (math.sqrt(2) * (size + 0.02) for size in PAYLOAD_SIZE[1:])
# Lengths of its nose and tail cone, and the width at their ends for a full width of one.
NOSE_LENGTH, NOSE_END = 0.08, 0.44
AVIONICS_LENGTH, BOOM_OVERLAP = 0.12, 0.15
CONE_LENGTH = max(max(BODY_WIDTH, BODY_HEIGHT) * TAIL_CONE, AVIONICS_LENGTH + BOOM_OVERLAP)
CONE_END = 0.47


def body_shape(length):
    """Average perimeter and section for a largest one of one, and the centre of the skin."""
    ends = ((NOSE_LENGTH, NOSE_END), (CONE_LENGTH, CONE_END))
    nose, cone = (taper * (1 - end) / 2 for taper, end in ends)
    section = 1 - sum(taper * (1 - (1 + end + end**2) / 3) for taper, end in ends) / length
    moment = length**2 / 2 - nose * NOSE_LENGTH / 3 - cone * (length - CONE_LENGTH / 3)
    skin = length - nose - cone
    return skin / length, section, moment / skin
