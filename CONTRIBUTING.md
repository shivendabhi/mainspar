# Contributing

## Build and test

Install [Rust](https://rustup.rs) 1.93 or later. Run these commands before you commit:

```
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked --release
```

The tests take about five minutes, because many of them size whole aircraft. `cargo test` without `--release` skips those tests.

To test the Python package, [install it](python/README.md) and run its tests from the root of the repository:

```
python -m pip install ./python
python -m unittest discover python/tests
```

The CI runs the same checks on Linux and Windows.

## Find your way in the code

| Path | Contents |
|---|---|
| `src/study.rs` | The comparison of concepts, with ranges and sensitivities |
| `src/sizing/problem.rs` | One aircraft worked through lift, trim, power, energy, and mass. Start here |
| `src/sizing/unknowns.rs` | The numbers that sizing finds, and their ranges |
| `src/sizing/requirements.rs` | Everything that the aircraft must meet |
| `src/sizing/search.rs` | The search for the best aircraft |
| `src/goal.rs` | What makes one aircraft better than another |
| `src/steps.rs` | An aircraft one decision at a time |
| `src/corrections.rs` | Better numbers that correct the models |
| `src/aero/`, `src/power/`, `src/structure/` | The models |
| `data/` | The numbers that the models read, and the published aircraft |
| `python/` | The Python package |
| `examples/` | Examples in Rust |
| `compare/aerosandbox/` | The same study in AeroSandbox, to check the arithmetic and the solver |

The optimizer needs gradients. Write a model function for any `Scalar`, so that it works with plain numbers and with numbers that carry a gradient.

## Change the data

- Give every number a source. If a number has no source, start its `source` text with "Assumption".
- In `data/aircraft/`, give the page of every value. Keep the number and the unit as the source prints them.
- Do not add the source documents. They belong to their authors, and a test rejects them.

`tests/weighed_aircraft/predictions.txt` holds the calculated masses of the published aircraft. When a change of the weight model or its data moves them on purpose, write the file again and look at the difference. In Bash, run this command:

```
UPDATE_PREDICTIONS=1 cargo test --test weighed_aircraft
```

The same tests calculate the ranges of `as_built` and `landing_gear` in `data/materials.toml` from the weighed parts. If one of these tests fails, it prints the new range.

After a change that moves the answers of the examples, also write [the designs of the AeroSandbox study](compare/aerosandbox/README.md) again.
