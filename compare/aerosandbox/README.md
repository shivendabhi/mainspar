# The same study in AeroSandbox

This folder sizes the aircraft of `examples/compare_concepts.rs`, and one with a V tail, with [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox) in place of mainspar. The equations and constants are the same, so it checks the arithmetic and the solver of mainspar, and not its models. You do not need it to use mainspar.

## Run the study

You need Python 3.12. From this folder, run these commands:

```
python -m pip install -r requirements.txt
python check.py
python study.py
```

- `check.py` calculates the parts of the aircraft in `designs.toml`, and compares them with those of mainspar.
- `study.py` sizes every concept from the same starting points as mainspar, and compares the answers. It takes several minutes. CasADi prints warnings about `NaN` while it searches, and you can ignore them when the table has a mass for every concept.

## Update the designs

`designs.toml` holds the answers of mainspar. After a change to a model, write it again from the root of the repository:

```
cargo run --release --example export_designs > compare/aerosandbox/designs.toml
```

Windows PowerShell 5.1 writes `>` in a different encoding, so use another shell there.
