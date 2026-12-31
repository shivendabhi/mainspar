"""Sizes an aircraft whose wing is as stiff and as strong as CalculiX says."""

import sys

from check import CONCEPT, study

from mainspar import checks

models = study(sys.argv[1] if len(sys.argv) > 1 else "carbon-spar-ribs")
rounds, corrected = models.refine(CONCEPT, checks.calculix, source="CalculiX")
for number, aircraft in enumerate(rounds, 1):
    flex = aircraft.wing_flex
    print(
        f"round {number}: {aircraft.takeoff_mass:.4f} kg, tips rise {flex.tip_rise * 1e3:.2f} mm "
        f"and turn {flex.fastest_tip_twist:.4f} rad at the highest airspeed"
    )
print(f"the wing buckles at {checks.buckling(corrected, rounds[-1]):.1f} times its ultimate lift")
