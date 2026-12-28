"""Sizes an aircraft whose wing is as stiff as CalculiX says."""

import sys

from check import CONCEPT, stiffness, study

style = sys.argv[1] if len(sys.argv) > 1 else "carbon-spar-ribs"
models = study(style)


def better(design):
    bending, twist = stiffness(models.evaluate(CONCEPT, design), style)
    return {"wing bending stiffness": bending, "wing twist stiffness": twist}


rounds, corrected = models.refine(CONCEPT, better, source="CalculiX")
for number, aircraft in enumerate(rounds, 1):
    flex = aircraft.wing_flex
    print(
        f"round {number}: {aircraft.takeoff_mass:.4f} kg, tips rise {flex.tip_rise * 1e3:.2f} mm "
        f"and turn {flex.fastest_tip_twist:.4f} rad at the highest airspeed"
    )
