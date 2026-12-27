# Size aircraft for your mission

This guide shows how to describe a mission, compare concepts, and read the result. It uses Python first. [Use mainspar from Rust](#use-mainspar-from-rust) shows the same steps in Rust.

Before you start, [install the Python package](../python/README.md).

## Describe the mission

Save this script as `my_study.py`, and change its numbers:

```python
from mainspar import Avionics, Concept, Mission, Rules, Study, Style

study = Study(
    mission=Mission(
        payload_mass=0.8,
        payload_size=(0.20, 0.10, 0.08),
        distance=40e3,
        time_limit=45 * 60,
        headwind=4.0,
        stall_speed=9.0,
        climb_rate=2.5,
        climb_height=100.0,
        battery_reserve=0.25,
        altitude=500.0,
        temperature=298.15,
    ),
    concepts=[
        Concept("Plain wing", flaps=False, motors=1),
        Concept("Flaps", flaps=True, motors=1),
        Concept("Flaps and V tail", flaps=True, motors=1, tail="vee"),
    ],
    style=Style(wing="carbon-spar-ribs", tail="film", body="wood-frame", landing_gear=True),
    avionics=Avionics(mass=0.25, power=8.0, flap_mass=0.05),
    battery_voltage=16.8,
    rules=Rules(static_margin=0.08, gust_speed=7.5),
)

result = study.solve()
print("Winner:", result.winner)

for contender in result.ranked:
    print(f"\n{contender.name}")
    print(f"  takeoff mass {contender.mass.value:.2f} kg")
    print(f"  range        {contender.mass.low:.2f} to {contender.mass.high:.2f} kg")
    print(f"  wing         {contender.wing_span:.2f} m span, {contender.wing_area:.2f} m2")
    print(f"  airspeed     {contender.airspeed:.1f} m/s")
    print(f"  battery      {contender.masses['battery']:.2f} kg")
    print(f"  controlled by {', '.join(contender.controlling)}")

for failure in result.failed:
    print(f"\n{failure.name} does not fly the mission")
    for requirement, share in failure.limiting.items():
        print(f"  misses {requirement} by {share:.1%}")
    for change in failure.flies_with:
        print(f"  flies with {change}")

result.report("my-report.html")
```

All quantities are in SI units: metres, kilograms, seconds, watts, volts, and kelvin. The [reference](reference.md) explains each input.

These inputs need the most care:

- **`payload_size`** is the box that the body must fit around. The length lies along the body.
- **`time_limit`** and **`headwind`** set the lowest cruise airspeed. It is the distance divided by the time limit, plus the headwind.
- **`stall_speed`** is the highest stall speed that you accept. It sets the size of the wing, so choose it for the way you launch and land.
- **`avionics`** covers the autopilot, radio, servos, and wiring. mainspar does not estimate them.
- **`battery_voltage`** is the voltage of the full pack. A full lithium-ion cell has 4.2 V, so a pack of four cells in series has 16.8 V.
- **`rules`** holds the margins of the design, such as the safety factor. You can leave it out to keep the [defaults](reference.md#rules).

Run the script:

```
python my_study.py
```

A study of three or four concepts takes one to three minutes. Ctrl+C has no effect until it ends. If an input is not valid, `solve` raises a `ValueError` that names it. For example, a temperature in degrees Celsius gives this message:

```
ValueError: the brief needs a temperature from 200 to 340 K
```

## Read the result

The script prints this result:

```
Winner: None

Flaps and V tail
  takeoff mass 2.34 kg
  range        1.95 to 3.35 kg
  wing         1.64 m span, 0.34 m2
  airspeed     18.8 m/s
  battery      0.37 kg
  controlled by stall speed, arrival in time, climb rate, battery energy, battery behind the nose, battery in front of the payload, body length, tail size, boom stiffness, propeller around the body, motor voltage in the climb, motor current in the climb

Flaps
  takeoff mass 2.35 kg
  range        1.95 to 3.41 kg
  wing         1.66 m span, 0.35 m2
  airspeed     18.8 m/s
  battery      0.38 kg
  controlled by stall speed, arrival in time, climb rate, battery energy, battery behind the nose, body length, static margin, tail size, boom stiffness, propeller around the body, motor voltage in the climb, motor current in the climb

Plain wing
  takeoff mass 2.37 kg
  range        1.93 to 3.59 kg
  wing         1.80 m span, 0.40 m2
  airspeed     18.8 m/s
  battery      0.40 kg
  controlled by stall speed, arrival in time, climb rate, battery energy, battery behind the nose, body length, static margin, tail size, boom stiffness, propeller around the body, motor voltage in the climb, motor current in the climb
```

**The takeoff mass** has a best estimate and a 90% range. The range covers what is not known at this stage, such as how heavily you build and how much drag the fittings add.

**The winner** is `None` here, because the three concepts tie. `contender.ties` is `True` for each of them. The result cannot tell you which one is lightest, so choose by cost, ease of building, or what you know already.

**The controlling requirements** have no room left. The [reference](reference.md#requirements) explains each of them. If you relax one of them, the aircraft can get lighter. `contender.costs` holds the change of takeoff mass, in kilograms, for one more unit of each requirement.

### When a concept does not fly the mission

The mission may ask for too much. With a distance of 200 km and a time limit of two hours, the same script prints this result:

```
Winner: None

Plain wing does not fly the mission
  misses arrival in time by 12.0%
  flies with fittings.share at its low end

Flaps does not fly the mission
  misses arrival in time by 7.2%
  flies with fittings.share at its low end
  flies with surface.section_drag at its low end

Flaps and V tail does not fly the mission
  misses arrival in time by 6.8%
  flies with fittings.share at its low end
  flies with surface.section_drag at its low end
```

`limiting` names the requirements in the way. It also gives the share by which the closest aircraft misses each of them. Relax one of these requirements first.

`flies_with` lists the uncertain inputs that would let the concept fly. In this example, each concept could fly the mission if its fittings had as little drag as the low end of the range. When `flies_with` is empty and `limiting` is not, no single input makes the concept fly.

## Read the report

`result.report("my-report.html")` writes one HTML file that you can open in any browser. Each number has a small letter:

- **C** is calculated by the models.
- **S** comes from a source, such as your brief.
- **E** is an estimate with a range.

Point at a number to see its source or its range. The report has these sections:

| Section | What it tells you |
|---|---|
| The first table | The takeoff mass of each concept, and whether the difference from the lightest is larger than the uncertainty |
| Concepts that do not fly this mission | What is in the way. The section appears only when a concept fails |
| What was compared | The concepts, and how they are built |
| What you asked for, and what it costs | The change of takeoff mass when each requirement gets 1% larger |
| What holds each design back | The requirements with no room left, and the room in the others |
| How the mass changes with the mission | The takeoff mass when the three most expensive numbers of the mission change by up to 20% |
| Checks to redo by hand | The stall, climb, battery, and weight, step by step |
| What the order depends on | The uncertain inputs that move the difference between two concepts the most |
| Other inputs | The rest of your brief |

Two parts of the report help you to decide what to do next:

- **To settle a tie,** look at the first rows of "What the order depends on". They show which measurement tells you the most about the order, such as a test of your propeller.
- **To check whether the design is at the edge of the models,** look at "Dimensions at the edge of what the models cover". A design could be lighter past that edge, but mainspar does not look there.

## Use mainspar from Rust

The Rust library has the same models as the Python package. In Rust you can also use masses that you know, and change the properties of materials.

The crate is not on crates.io. Clone the repository next to your project, and add it to your `Cargo.toml`:

```toml
[dependencies]
mainspar = { path = "../mainspar" }
```

Build your project with `--release`. Without optimization, a study takes many times longer.

The examples are the best starting point. Copy the brief in `examples/common/mod.rs`, and change its numbers.

| Example | What it does |
|---|---|
| `deliver_2kg` | Sizes one concept with `sizing::size` |
| `compare_concepts` | Compares four concepts with `study::compare` |
| `known_masses` | Sizes one concept again with masses that are known |

To run an example, give its name:

```
cargo run --release --example compare_concepts
```

To write the report from a study, call `report::html`:

```rust
let study = compare(&brief, &entries, &models, 16)?;
std::fs::write("report.html", report::html(&brief, &study, &models)?)?;
```

To read the documentation of every type, run `cargo doc --open` in the repository.

### Use a mass that you know

After you weigh a part, or choose a motor from a data sheet, give its mass to mainspar. The rest of the aircraft adapts to it.

1. Size the aircraft without known masses.
2. Make a `KnownMass` for each part, from the list in `calculated`:

   ```rust
   let known = vec![KnownMass {
       part: "wing".to_owned(),
       mass: 1.20,
       source: SourceId("workshop scale".to_owned()),
   }];
   ```

3. Put the known masses in the brief, and size the aircraft again:

   ```rust
   brief.updates = MassUpdates::new(&first.calculated, known)?;
   ```

A part is one line of the mass list, such as `wing spar`, or a whole component, such as `wing`.

The `known_masses` example does this for a wing and a motor. It prints this result:

```
calculated: 7.41 kg
  0.068  wing spar
  0.017  wing spar joints
  0.382  wing foam core
  0.433  wing skin
  0.094  wing hinge closeouts
  0.060  wing glue
  0.303  motors
with known masses: 7.65 kg
  1.242  wing
  0.296  motors
```

The new wing weighs 1.242 kg and not the 1.20 kg that was given. The known mass belongs to the wing of the first design. The heavier aircraft needs a larger wing, and the known mass grows in the same proportion as the calculated one.

### Change a property

Materials, allowances, and stock sizes are properties in `data/materials.toml`. Each has a best estimate and a 90% range. To replace one, insert your own estimate before you size the aircraft:

```rust
brief.properties.insert(
    "foam.density".to_owned(),
    Estimate { value: 32.0, low: 31.0, high: 33.0 },
)?;
```

The name must be the same as in `data/materials.toml`. You cannot replace the numbers of the other data files in this way.
