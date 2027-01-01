# Contributing

You need [Rust](https://rustup.rs) 1.93 or later, and Python 3.11 or later for the Python package.

## Run the checks

Run these commands before you commit:

```
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked --release
```

Many tests size whole aircraft, so the last command takes several minutes. While you work, `cargo test` without `--release` skips the slow ones.

For a change to the Python package or to a type that it returns, also run:

```
python -m pip install ./python
python -m unittest discover python/tests
```

CI runs all of these checks on Linux and Windows.

## Find your way around

Start with `src/sizing/problem.rs`. Its function `evaluate` takes one aircraft through lift, trim, power, energy, and mass, and shows how the models fit together.

| Path | Contents |
|---|---|
| `src/sizing/unknowns.rs` | The numbers that sizing finds, and their ranges |
| `src/sizing/requirements.rs` | What an aircraft must meet |
| `src/sizing/search.rs` | The search for the best aircraft |
| `src/goal.rs` | What makes one aircraft better than another |
| `src/steps.rs` | An aircraft one decision at a time |
| `src/study.rs` | The comparison of concepts and of airfoils, the ranges, and the sensitivities |
| `src/corrections.rs` | Better numbers that correct the models |
| `src/parts.rs` | The wing and the tail as solids, and the STEP file |
| `src/aero/`, `src/power/`, `src/structure/` | The models |
| `python/` | The Python package. `python/src/lib.rs` connects it to the Rust library |
| `data/` | The numbers that the models read, and the published aircraft that the tests use |
| `compare/aerosandbox/` | The same sizing problem in another program, as a check |
| `python/mainspar/checks/` | Checks of the wing in CalculiX and of the body in SU2, and the drag from glides |
| `compare/calculix/`, `compare/su2/` | Problems with known answers for these checks |

The optimizer needs the slope of every result. Write model functions for any `Scalar`, and they work both with plain numbers and with numbers that carry a gradient.

## Change a number in `data/`

- Give the source of the number. If there is none, start the `source` text with "Assumption".
- In `data/aircraft/`, copy the value and unit as the report prints them, and give the page.
- Do not commit the reports. They belong to their authors, and a test fails if one is in `data/`.

Three sets of stored results follow from the models. Update them when you change the results on purpose, and look at the difference before you commit it.

- **Masses of the published aircraft** are in `tests/weighed_aircraft/predictions.txt`. In Bash, this command writes the file again:

  ```
  UPDATE_PREDICTIONS=1 cargo test --test weighed_aircraft
  ```

- **Ranges of `as_built` and `landing_gear`** in `data/materials.toml` come from the weighed parts. If they no longer agree, the same test fails and prints the new range.
- **Designs for the AeroSandbox check** are in `compare/aerosandbox/designs.toml`. [Its README](compare/aerosandbox/README.md#update-the-designs) gives the command.
