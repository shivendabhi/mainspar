"""Compares how far a wing of each style bends and twists in CalculiX and in mainspar."""

import sys
from concurrent.futures import ThreadPoolExecutor

from mainspar import Avionics, Concept, Mission, Style, Study

from wing import SPAN, TWIST_AT, solve, wing_of

GRAVITY = 9.80665
CONCEPT = Concept("plain", flaps=False, motors=1)
STYLES = {
    "shell": Style(wing="shell", tail="shell", body="shell", landing_gear=False),
    "carbon-spar-ribs": Style(wing="carbon-spar-ribs", tail="film", body="wood-frame", landing_gear=False),
    "wood-ribs": Style(wing="wood-ribs", tail="film", body="wood-frame", landing_gear=False),
}


def study(style):
    return Study(
        mission=Mission(
            payload_mass=1.0,
            payload_size=(0.3, 0.12, 0.12),
            distance=60e3,
            time_limit=4200.0,
            headwind=5.0,
            stall_speed=9.0,
            climb_rate=2.0,
            climb_height=120.0,
            battery_reserve=0.2,
        ),
        style=STYLES[style],
        avionics=Avionics(mass=0.35, power=10.0, flap_mass=0.08),
        battery_voltage=25.2,
    )


def stiffness(aircraft, style):
    """Of the wing in CalculiX divided by that in mainspar, in bending and in twist."""
    wing, flex = wing_of(aircraft, style), aircraft.wing_flex
    movement = solve(wing, aircraft.takeoff_mass * GRAVITY)
    step = TWIST_AT / SPAN
    chords = [wing.chord((i + 0.5) * step) / wing.root_chord for i in range(SPAN)]
    twist = sum(step * wing.half_span / (flex.torsion_stiffness * c**3) for c in chords)
    return flex.tip_rise / movement.tip_rise, twist / movement.twist


def compare(style):
    aircraft = study(style).size(CONCEPT)
    bending, twist = stiffness(aircraft, style)
    return f"{style:18}{bending:8.3f}{twist:8.3f}"


if __name__ == "__main__":
    print("Stiffness in CalculiX divided by that in mainspar")
    print(f"{'wing':18}{'bending':>8}{'twist':>8}")
    with ThreadPoolExecutor() as pool:
        for line in pool.map(compare, sys.argv[1:] or STYLES):
            print(line)
