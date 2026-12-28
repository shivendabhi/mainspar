# The same sizing problem in AeroSandbox

This folder writes the equations of mainspar a second time, in Python, and solves them with [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox). If both programs arrive at the same aircraft, an error in the arithmetic or the optimizer of mainspar is unlikely. It covers aircraft with moulded shells, as in the examples. The equations and constants are the same in both, so agreement says nothing about how well the models match real aircraft.

It covers the four concepts of `examples/compare_concepts.rs`, and one with a V tail. You do not need it to use mainspar.

## Run the check

You need Python 3.12. From this folder, run:

```
python -m pip install -r requirements.txt
python check.py
python study.py
```

- `check.py` takes the aircraft in `designs.toml`, calculates each one again, and compares every result.
- `study.py` sizes every concept from the same starting points as mainspar, and compares the aircraft that the two programs find. It takes several minutes. CasADi prints warnings about `NaN` during the search. Ignore them if the table has a mass for every concept.

## Update the designs

`designs.toml` holds the aircraft that mainspar found. After a change to a model or a requirement, make the same change in this folder. Then write the file again from the root of the repository:

```
cargo run --release --example export_designs > compare/aerosandbox/designs.toml
```

Use a shell other than Windows PowerShell 5.1, which writes the file in another encoding.
