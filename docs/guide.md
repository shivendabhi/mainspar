# Size aircraft for your mission

This guide shows how to describe a mission, compare concepts, and run your own studies. It uses Python. The Rust library does the same, and [Use mainspar from Rust](#use-mainspar-from-rust) shows where to start.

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
    aircraft, mass = contender.aircraft, contender.merit
    print(f"  takeoff mass {mass.value:.2f} kg")
    print(f"  range        {mass.low:.2f} to {mass.high:.2f} kg")
    print(f"  wing         {aircraft.flown.wing_span:.2f} m span, {aircraft.flown.wing_area:.2f} m2")
    print(f"  airspeed     {aircraft.flown.airspeed:.1f} m/s")
    print(f"  battery      {aircraft.masses['battery']:.2f} kg")
    print(f"  controlled by {', '.join(aircraft.controlling)}")

for failure in result.failed:
    print(f"\n{failure.name} does not fly the mission")
    for requirement in failure.limiting:
        print(f"  misses {requirement.name} by {requirement.excess:.1%}")
    for change in failure.flies_with:
        print(f"  flies with {change}")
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

**The controlling requirements** have no room left. The [reference](reference.md#requirements) explains each of them. If you relax one of them, the aircraft can get lighter. [See what matters](#see-what-matters) shows by how much.

**To settle a tie,** look at the first entries of `contender.drivers`. They show which measurement tells you the most about the order, such as a test of your propeller.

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

`limiting` holds the requirements in the way, and how far the closest aircraft misses each of them. Relax one of these requirements first.

`flies_with` lists the uncertain inputs that would let the concept fly. In this example, each concept could fly the mission if its fittings had as little drag as the low end of the range. When `flies_with` is empty and `limiting` is not, no single input makes the concept fly.

## Size one concept

`size` finds the best aircraft of one concept, without ranges. It takes a few seconds.

```python
concept = Concept("Flaps", flaps=True, motors=1)
aircraft = study.size(concept)
```

The result is an `Aircraft`, or a `NoAircraft` when the concept does not fly the mission. The aircraft holds everything that the models worked out: the dimensions, the mass and place of each part, the drag by source, the power and its losses, and every requirement. The [reference](reference.md#aircraft) lists the fields.

Look at `aircraft.at_model_limit` too. It names the numbers that stopped at the edge of what the models cover. A better aircraft may lie past that edge, but mainspar does not look there.

## Arrive at an aircraft step by step

`steps` goes from the range equation to the aircraft one decision at a time, and keeps a record. It takes about a minute. [How mainspar works](how-it-works.md#arrive-at-an-aircraft-step-by-step) explains the steps.

```python
steps = study.steps(concept, guesses={"lift_to_drag": 14.0})

for decision in steps.decisions:
    print(decision.name)
    for trial in decision.trials:
        if trial.aircraft is not None:
            print(f"  {trial.value:.3f}  {trial.aircraft.takeoff_mass:.3f} kg")

print(steps.gap)
```

Each trial holds a whole aircraft, so you can show why a value is better: less drag, a lighter spar, or a smaller battery. `steps.gap` compares the last aircraft with the one from solving everything together.

If `steps.first` is `None`, the mission does not close with the guesses. Start again from [other guesses](reference.md#steps), or with an easier mission.

## Fix a dimension

Put any number that sizing finds in `fixed`, and mainspar sizes the rest around it. The names are those in `aircraft.unknowns`.

```python
from dataclasses import replace

from mainspar import sweep

studies = [replace(study, fixed={"wing_span": span}) for span in (1.4, 1.6, 1.8, 2.0)]
aircraft = sweep(studies, concept)
```

`sweep` sizes one aircraft for each study. The studies can differ in any number, such as the distance or the stall speed. Put them in an order in which the aircraft changes little by little.

To see what an aircraft does with other dimensions, without sizing it again, use `evaluate`. Its requirements tell what the aircraft misses.

```python
longer = study.evaluate(concept, aircraft[1].unknowns | {"wing_span": 1.7})
```

## Choose what is best

Without a score, mainspar looks for the least takeoff mass. For anything else, write a formula. This study looks for the longest flight at up to 3 kg:

```python
from mainspar import Score

longest = replace(
    study,
    mission=replace(study.mission, max_takeoff_mass=3.0, time_limit=24 * 3600),
    score=Score(lambda flown: flown.flight_time, distance=(10e3, 500e3)),
)
```

- **The formula** takes a [`Flown`](reference.md#flown) and gives a number above zero. More is better. It must change smoothly, so use the distance and not the number of whole laps.
- **`distance`** and **`payload_mass`** in a score open a range for the search. Without them, the values in the mission hold.
- **A limit** keeps the aircraft from growing without end. Use `max_takeoff_mass` or `max_wing_span` in the mission.

Every method takes the score into account, and `contender.merit` is then the score.

## See what matters

`sensitivities` gives the change of the takeoff mass or the score with each number that went in. The design adapts to the change.

```python
best = study.size(concept)
for sensitivity in study.sensitivities(concept, best)[:10]:
    print(f"{sensitivity.per_percent:+.4f} kg for 1% more {sensitivity.name}")
```

The list covers the numbers of the mission and the rules, and the uncertain inputs of the models, such as `battery.energy_per_mass`. The largest change comes first. A comparison gives the same list in `contender.sensitivities`.

## Use better numbers

When you weigh a part, measure the drag, or run a more exact program, give the number to mainspar. The models then agree with it, and the rest of the aircraft adapts.

```python
weighed = study.corrected(concept, best, {"wing": 0.38, "drag": 2.7}, source="workshop")
second = weighed.size(concept)
```

The numbers belong to the aircraft that you give, which is `best` here. The second aircraft is a little different, so its wing has a different mass. Get better numbers for that aircraft too, and correct again. The further an aircraft is from the ones that you checked, the less a correction says about it, so away from them a correction changes by a factor of 1.5 at most.

You can correct:

- `"drag"` of the whole aircraft in cruise, in newtons
- `"stall lift"`, the most that the aircraft can lift at the stall speed, in newtons
- `"energy"` that the flight takes out of the battery, in joules, with the propeller at the speed that holds the airspeed
- the mass of any part, such as `"wing skin"`, or of a whole component, such as `"wing"`

If a program can work out the better numbers, `refine` goes around until the takeoff mass or the score stays the same:

```python
def better(design):
    return {"drag": my_drag_program(design)}

rounds, corrected = study.refine(concept, better, source="my program")
```

`design` holds the unknowns of an aircraft. In each round, `refine` also asks for a few designs next to the aircraft. That corrects how the drag changes with the wing span, the wing chord, the airfoil thickness, and the airspeed. To choose other dimensions, use `along`.

## Use mainspar from Rust

The Python package is a thin layer over the Rust library. In Rust you can also change the properties of materials.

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
| `corrections` | Sizes one concept again with a weighed wing and a measured drag |

To run an example, give its name:

```
cargo run --release --example compare_concepts
```

| Python | Rust |
|---|---|
| `Study.solve` | `study::compare` |
| `Study.size`, `sweep`, `Study.evaluate` | `sizing::size`, `sizing::sweep`, `sizing::evaluate` |
| `Study.steps` | `steps::walk` |
| `Study.sensitivities` | `study::sensitivities` |
| `Study.corrected`, `Study.refine` | `Brief::correct`, `corrections::refine` |
| `Study.score` | `goal::Goal::Highest` in `Brief::goal` |

To read the documentation of every type, run `cargo doc --open` in the repository.

### Change a property

Materials, allowances, and stock sizes are properties in `data/materials.toml`. Each has a best estimate and a 90% range. To replace one, insert your own estimate before you size the aircraft:

```rust
brief.properties.insert(
    "foam.density".to_owned(),
    Estimate { value: 32.0, low: 31.0, high: 33.0 },
)?;
```

The name must be the same as in `data/materials.toml`. You cannot replace the numbers of the other data files in this way.
