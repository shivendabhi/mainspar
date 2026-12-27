# mainspar

mainspar sizes small battery aircraft for a mission. You describe the mission and the aircraft concepts that you allow, such as one motor or two, with or without flaps. mainspar finds the lightest aircraft of each concept, gives its takeoff mass with a 90% range, and tells you whether one concept is clearly the lightest.

This is the result for an aircraft that carries 2 kg over 100 km in one hour, against a wind of 5 m/s:

```
Flaps, one motor          7.01 kg, 5.51 to 11.15
Flaps, two motors         7.29 kg, 5.58 to 12.08
Plain wing, one motor     7.41 kg, 5.66 to 12.80
Plain wing, two motors    7.76 kg, 5.76 to 14.10
Winner: none. The report says why
```

There is no winner, because the ranges are wider than the differences between the concepts. The report names the inputs that would settle the order.

For each concept you get:

- the dimensions of the lightest aircraft, and the mass of every part
- the requirements that control the design, and what each one costs in takeoff mass
- a report in one HTML file, with the source of every number and checks that you can redo by hand

This is an early release for concept studies. Check a design with your own analysis and tests before you build or fly it.

## Quick start in Python

You need Python 3.11 or later and [Rust](https://rustup.rs) 1.93 or later. Clone this repository, and run these commands from its root:

```
python -m pip install ./python
python python/examples/deliver.py
```

The example prints the table above and writes `report.html` in the current folder. It takes a minute or two. If the installation stops on Windows, see [Install the Python package](python/README.md).

To size an aircraft for your own mission, follow the [guide](docs/guide.md).

## Quick start in Rust

You need [Rust](https://rustup.rs) 1.93 or later. From the root of the repository, run this command:

```
cargo run --release --example deliver_2kg
```

It sizes one concept in a few seconds, and prints the aircraft. The output starts with these lines:

```
takeoff mass  7.41 kg
wing span     2.62 m
wing area     0.711 m2
airspeed      32.8 m/s
```

## Documentation

- [Guide](docs/guide.md): size aircraft for your own mission, read the result, and use masses that you know.
- [Reference](docs/reference.md): every input and result, with its unit and default.
- [How mainspar works](docs/how-it-works.md): the models, the comparison, and what this release covers.
- [Data sources](docs/data-sources.md): where the numbers in `data/` come from.
- [Contributing](CONTRIBUTING.md): build, test, and change mainspar.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
