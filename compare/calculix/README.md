# Wings in CalculiX

`mainspar.checks.calculix` works out the stiffness and the strength of a wing with the finite element program [CalculiX](https://www.calculix.de). This folder tests it. You do not need the folder to use mainspar.

## Run it

You need the `mainspar` package and CalculiX. If the command that starts CalculiX is not `ccx`, put it in the environment variable `CALCULIX`. From this folder, run:

```
python known.py
python check.py
python refine.py wood-ribs
```

- `known.py` solves three problems with a known answer. A tube bends, a flat plate buckles, and a curved plate buckles.
- `check.py` sizes an aircraft with each style of wing for four missions, and compares its wing in CalculiX with the formulas. With `--fine 2`, every element is half as long.
- `refine.py` sizes an aircraft with one style of wing, corrects its wing with CalculiX, and sizes it again, until the aircraft stays the same.

## What the model contains

The skin, the web, and the spar caps are shells. The nose box of a wing with a carbon spar has a core between two faces, and so has its web. A cap is a strip of the web with the area and the stiffness of the cap. Shell wings have a solid foam core, and other wings have ribs. The wing is clamped at its root.

For bending, the lift acts on the web. For twist, a pair of forces turns the tip.

## Read the results

`bending` and `twist` are the stiffness in CalculiX divided by that of the formulas. A shell wing resists twist better than the formula says. The formula is for an empty tube, but the foam ties the upper skin to the lower one.

`formula` and `CalculiX` are the lift at which the first part fails, divided by the ultimate lift. A wing that is just strong enough has a 1.

`buckling` is the same for the first part that buckles. The elements are too long to show how a skin wrinkles on foam. The curved nose box of a wing with a carbon spar buckles later than the formula says, because the formula is for a flat plate. mainspar keeps the flat plate, since a real nose box is never quite smooth.

Balsa sheeting buckles early, so neither program counts it in bending.
