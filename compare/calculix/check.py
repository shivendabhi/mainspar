"""Compares wings of each style, for four missions, in CalculiX and in mainspar."""

import argparse
import time
from concurrent.futures import ThreadPoolExecutor
from itertools import product

from mainspar import Avionics, Concept, Mission, Style, Study
from mainspar.checks._calculix import buckling_factor, test_wing
from mainspar.checks._wing import Fineness

CONCEPT = Concept("plain", flaps=False, motors=1)
STYLES = {
    "shell": Style(wing="shell", tail="shell", body="shell", landing_gear=False),
    "carbon-spar-ribs": Style(
        wing="carbon-spar-ribs", tail="film", body="wood-frame", landing_gear=False
    ),
    "wood-ribs": Style(wing="wood-ribs", tail="film", body="wood-frame", landing_gear=False),
}
# Payload in kilograms, distance in kilometres, time in minutes, and stall speed in m/s.
MISSIONS = {
    "small": (0.3, 30, 35, 8.0),
    "usual": (1.0, 60, 70, 9.0),
    "fast": (1.5, 80, 55, 13.0),
    "heavy": (5.0, 60, 60, 12.0),
}


def study(style, mission="usual"):
    payload, distance, time_limit, stall_speed = MISSIONS[mission]
    return Study(
        mission=Mission(
            payload_mass=payload,
            payload_size=(0.3, 0.12, 0.12),
            distance=distance * 1e3,
            time_limit=time_limit * 60.0,
            headwind=5.0,
            stall_speed=stall_speed,
            climb_rate=2.0,
            climb_height=120.0,
            battery_reserve=0.2,
        ),
        style=STYLES[style],
        avionics=Avionics(mass=0.35, power=10.0, flap_mass=0.08),
        battery_voltage=25.2,
    )


def compare(case):
    style, mission, fineness = case
    models = study(style, mission)
    aircraft = models.size(CONCEPT)
    begin = time.perf_counter()
    found = test_wing(models, aircraft, fineness)
    middle = time.perf_counter()
    buckling = buckling_factor(models, aircraft)
    end = time.perf_counter()
    parts = ", ".join(f"{part} {value:.2f}" for part, value in found.strength.items() if value < 2)
    return (
        f"{style:18}{mission:8}{aircraft.takeoff_mass:6.2f}{found.bending:9.3f}{found.twist:8.3f}"
        f"{found.formula:9.2f}{min(found.strength.values()):10.2f}{buckling:10.2f}"
        f"{middle - begin:8.1f}{end - middle:6.1f}  {parts}"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fine", type=int, default=1, help="divide every element by this number")
    parser.add_argument("--workers", type=int, default=4)
    options = parser.parse_args()
    fineness = Fineness(*(options.fine * count for count in Fineness()))
    print("Lift at which each part fails, divided by the ultimate lift, and CalculiX/mainspar")
    print(
        f"{'wing':18}{'mission':8}{'kg':>6}{'bending':>9}{'twist':>8}{'formula':>9}"
        f"{'CalculiX':>10}{'buckling':>10}{'seconds':>14}  parts below 2"
    )
    with ThreadPoolExecutor(options.workers) as pool:
        for line in pool.map(compare, product(STYLES, MISSIONS, [fineness])):
            print(line, flush=True)
