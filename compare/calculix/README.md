# Wings in CalculiX

This folder builds a finite element model of a wing that mainspar has sized, and solves it with [CalculiX](https://www.calculix.de). The model tells how far the wing bends and twists. mainspar takes the results as [better numbers](../../docs/guide.md#use-better-numbers). You do not need this folder to use mainspar.

## Run it

You need the `mainspar` package and CalculiX. If the command that starts CalculiX is not `ccx`, put it in the environment variable `CALCULIX`. From this folder, run:

```
python check.py
python refine.py wood-ribs
```

- `check.py` sizes an aircraft with each style of wing, and prints the stiffness of its wing in CalculiX divided by the stiffness in mainspar.
- `refine.py` sizes an aircraft with one style of wing, corrects the stiffness with CalculiX, and sizes it again, until the aircraft stays the same.

## What the model contains

The skin, the web, and the spar caps are shells. A cap is a strip of the web with the area and the stiffness of the cap. Shell wings have a solid foam core, and other wings have ribs. The wing is clamped at its root.

For bending, the lift acts on the web. For twist, a pair of forces turns the tip.

## Compare the results

| Wing | Bending | Twist |
|---|---|---|
| `shell` | 1.05 | 1.17 |
| `carbon-spar-ribs` | 0.98 | 1.01 |
| `wood-ribs` | 0.99 | 1.02 |

A shell wing resists twist better than the formula says. The formula is for an empty tube, but the foam ties the upper skin to the lower one. The clamped root adds a smaller part. With elements of half the size, the number is 1.20.

Balsa sheeting buckles early, so neither program counts it in bending.
