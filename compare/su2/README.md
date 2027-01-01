# Bodies in SU2

`mainspar.checks.su2` works out the drag of a body with the flow solver [SU2](https://su2code.github.io). This folder tests it on bodies that NACA measured in a wind tunnel. You do not need the folder to use mainspar.

## Run it

You need the `mainspar` package and SU2. If the command that starts SU2 is not `SU2_CFD`, put it in the environment variable `SU2`. From this folder, run:

```
python known.py
```

It prints how much more or less drag each body has in SU2 than in the wind tunnel. A run takes about a minute, and `--workers` sets how many go side by side.

## What the bodies are

- Six round bodies from NACA Technical Note 614. Four forms gave a nose or a tail to the models.
- A round fuselage from NACA Report 540.
- A rectangular fuselage from the same report. The round one stands for it, and the drag grows with the perimeter.

All of them are polished and streamlined.

## What the model contains

The mesh is a slice of the air around a round body. The flow is steady, with the SST model of turbulence. The elements at the wall get thinner as the Reynolds number grows, so that they lie in the thinnest layer of the air.
