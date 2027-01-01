# mainspar

mainspar sizes small battery aircraft. You describe a mission, how you build, and the concepts you would consider, such as one motor or two. For each concept, mainspar works out the wing, tail, body, motor, propeller, and battery of the best aircraft.

It is a library, for Python and Rust. Every result is data that you can plot, tabulate, or feed into your own study. You get the mass of each part, each source of drag, the losses in the motor, and the room left in each requirement.

With mainspar you can:

- compare concepts, and see whether the difference between them is larger than what you do not know yet
- work from the range equation to a finished aircraft one decision at a time, and keep the reason for each decision
- choose an airfoil by the whole aircraft that it gives, and change it a little to suit that aircraft
- turn the aircraft into parts, and open them in a CAD program
- look for the lightest aircraft, or for the highest value of a formula that you write
- hold any dimension at a value you choose, and size the rest around it
- find out which inputs matter most, before you spend time on a test
- replace a calculated number with one that you measured, and size again
- check the wing in a finite element program and the body in a flow solver, and size again with what they find

## Example

Which concept should carry 2 kg over 100 km in one hour, against a wind of 5 m/s? `python/examples/deliver.py` compares four of them and prints the takeoff mass of each, with its 90% range:

```
Flaps, one motor          7.09 kg, 5.55 to 11.42
Flaps, two motors         7.40 kg, 5.63 to 12.45
Plain wing, one motor     7.46 kg, 5.68 to 13.03
Plain wing, two motors    7.84 kg, 5.78 to 14.45
Winner: none
```

Flaps with one motor gives the lightest aircraft, but mainspar does not call it the winner. Its lead is small enough that a better propeller on another concept, or less drag from fittings, could reverse the order. The result also names those inputs, so you know what to test first.

## Get started

You need Python 3.11 or later and [Rust](https://rustup.rs) 1.93 or later. Clone this repository, then run these commands from its root:

```
python -m pip install ./python
python python/examples/deliver.py
```

The first command compiles the library. The example then takes a minute or two. If the installation stops on Windows, see the [installation notes](python/README.md#windows-with-the-gnu-toolchain).

To use the Rust library without Python, run an example with Cargo:

```
cargo run --release --example deliver_2kg
```

It sizes one concept in a few seconds and prints the aircraft, part by part.

## Documentation

- The [guide](docs/guide.md) shows how to set up a study of your own and answer questions with it.
- [How mainspar works](docs/how-it-works.md) explains the method, the models, and what this release covers.
- The [reference](docs/reference.md) lists every input and result with its unit and default.
- [Data sources](docs/data-sources.md) says where the numbers in `data/` come from.
- [Contributing](CONTRIBUTING.md) covers the tests, and where to find things in the code.

mainspar is for concept studies. Check a design with your own analysis and tests before you build or fly it.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
