# Size aircraft for your mission

This guide builds one study in Python and then puts questions to it. Read the first two sections in order. After that, go to the question you have:

- [What is the best aircraft of one concept?](#size-one-concept)
- [Why does it look like that?](#arrive-at-an-aircraft-step-by-step)
- [What if I change a dimension or the mission?](#try-other-values)
- [Which airfoil should the wing have?](#choose-an-airfoil)
- [What do I cut and lay up?](#turn-the-aircraft-into-parts)
- [What if the lightest aircraft is not what I want?](#size-for-a-score)
- [Which inputs matter most?](#find-out-what-matters)
- [What if I have a measurement?](#use-better-numbers)
- [Can a slower program check the aircraft?](#check-with-a-slower-program)
- [What can a test flight tell?](#test-the-real-aircraft)

[Install the Python package](../python/README.md) first. To work in Rust instead, see [Use mainspar from Rust](#use-mainspar-from-rust).

## Describe the mission

A `Study` holds everything that mainspar needs to know. Save this as `my_study.py`, and change the numbers to your own:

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
```

Every quantity is in SI units, so the distance is in metres and the time limit is in seconds. The [reference](reference.md#study) describes each input. These have the largest effect, or are the ones that people get wrong:

- **`stall_speed`** is the fastest stall you accept, and it sets the size of the wing. Choose it for the way you launch and land.
- **`time_limit` and `headwind`** set the slowest cruise that still arrives in time. Drag grows with the square of the airspeed, so a tight limit costs a lot of battery.
- **`payload_size`** is the box that the body must fit around. Its length lies along the body.
- **`avionics`** covers the autopilot, radio, servos, and wiring. mainspar does not estimate them, so add up your own parts.
- **`battery_voltage`** is the voltage of the full pack. A full lithium-ion cell has 4.2 V, so four cells in series have 16.8 V.

`rules` holds the design margins, such as the safety factor. Leave it out to use the [defaults](reference.md#rules).

If an input makes no sense, the study raises a `ValueError` that says what it needs. A temperature in degrees Celsius gives this message:

```
ValueError: the brief needs a temperature from 200 to 340 K
```

## Compare the concepts

`solve` sizes the best aircraft of each concept and compares them. Add these lines to the script and run it. With three concepts it takes one to three minutes, and Ctrl+C has no effect until it ends.

```python
result = study.solve()
print("Winner:", result.winner)

for contender in result.ranked:
    mass, flown = contender.merit, contender.aircraft.flown
    print(
        f"{contender.name:18}{mass.value:.2f} kg, {mass.low:.2f} to {mass.high:.2f}"
        f"  span {flown.wing_span:.2f} m  battery {contender.aircraft.masses['battery']:.2f} kg"
    )
```

```
Winner: None
Flaps and V tail  2.47 kg, 2.05 to 3.54  span 1.70 m  battery 0.45 kg
Flaps             2.48 kg, 2.05 to 3.59  span 1.75 m  battery 0.45 kg
Plain wing        2.49 kg, 2.03 to 3.79  span 1.85 m  battery 0.47 kg
```

The three masses differ by 15 g, while the range of each is more than a kilogram wide. The range covers what nobody knows at this stage, such as how much glue you will use and how much drag the fittings add. A `winner` of `None` with several concepts in `ranked` means a tie. Choose between them for another reason, such as which one you can build best.

You can also try to break the tie. `drivers` lists the inputs that move a concept against the best one, with the strongest first:

```python
for driver in result.ranked[-1].drivers[:3]:
    print(f"{driver.input:45}{driver.at_low:+.3f} to {driver.at_high:+.3f} kg")
```

```
allowance.as_built                           -0.037 to +0.217 kg
max_lift.section of plain wings              +0.138 to -0.100 kg
max_lift.section of wings with flaps         -0.102 to +0.078 kg
```

The two numbers say how far the plain wing falls behind, or catches up, when the input is at the low and the high end of its range. `allowance.as_built` is how much heavier parts come out than calculated. If you know that you build light, the plain wing closes the gap. An input at the top of this list is the one to measure first.

### When a concept cannot fly the mission

A mission can ask for too much. The concept then appears in `result.failed`, with the requirements in its way:

```python
for failure in result.failed:
    print(failure.name, "does not fly the mission")
    for requirement in failure.limiting:
        print(f"  misses {requirement.name} by {requirement.excess:.1%}")
    for change in failure.flies_with:
        print(f"  flies with {change}")
```

The same study over 162 km in two hours prints this for the plain wing:

```
Plain wing does not fly the mission
  misses arrival in time by 2.5%
  flies with allowance.as_built at its low end
  flies with body.drag at its low end
  flies with fittings.share at its low end
  flies with max_lift.section at its high end
  flies with surface.section_drag at its low end
  flies with battery.energy_per_mass at its high end
  flies with propeller.torque at its low end
```

No aircraft with a plain wing can be fast enough with the battery that it can carry. The closest one is 2.5% too slow, so a longer time limit is the first thing to ask for. The last lines list the inputs that would be enough on their own. For example, the concept would fly if its fittings had as little drag as the low end of their range.

## Size one concept

`size` finds the best aircraft of one concept in a few seconds. It gives no ranges.

```python
concept = Concept("Flaps", flaps=True, motors=1)
best = study.size(concept)
```

`best` holds everything that the models worked out, so you can take any number from it:

```python
print(best.takeoff_mass, best.unknowns["wing_span"])
print(best.masses["wing spar"], best.performance.drag.induced)
print(best.controlling)
```

`controlling` names the requirements with no room left. They shape the aircraft, and you can often make it lighter by relaxing one of them. Look at `best.at_model_limit` too. It names dimensions that stopped at the edge of what the models cover, where a better aircraft may lie outside.

The [reference](reference.md#aircraft) lists every field. If no aircraft flies the mission, you get a `NoAircraft`, with the reasons in `limiting`.

### Get the shape to build

The dimensions in `best.design` are those of the aircraft in cruise, when the air bends and twists the wing. `best.wing_flex` gives the wing to build:

```python
import math

flex = best.wing_flex
print(f"washout {math.degrees(flex.build_washout):.2f} degrees")
print(f"tips {flex.tip_rise * 1000:.1f} mm lower")
print(f"twists off at {flex.twist_off_airspeed:.0f} m/s")
```

```
washout 1.96 degrees
tips 1.5 mm lower
twists off at 161 m/s
```

This wing is stiff, so the two shapes are almost the same. A fast aircraft with a wood wing shows more difference. `best.wing_flex.spar` lists the size of the spar from the root to the tip.

## Arrive at an aircraft step by step

`size` gives you an answer but no argument for it. `steps` starts from the range equation, settles one dimension after another, and records every value that it tried. It takes a minute or two.

```python
steps = study.steps(concept)

for decision in steps.decisions:
    print(decision.name)
    for trial in decision.trials:
        mark = "*" if trial.aircraft is decision.aircraft else " "
        mass = f"{trial.aircraft.takeoff_mass:.3f} kg" if trial.aircraft else "no aircraft"
        print(f" {mark} {trial.value:.3g}  {mass}")

print(f"{steps.gap:.2%} heavier than solving everything together")
```

Each trial is a whole aircraft, so you can show the reason for a decision and not only its result. Compare `performance.drag`, `masses`, or `controlling` between two trials to see what a longer span or a thinner airfoil bought.

The steps begin with [guesses](reference.md#steps), such as a lift over drag of 12. If you know better, pass your own, as in `guesses={"lift_to_drag": 14.0}`. If `steps.first` is `None`, the mission does not close with the guesses, and better ones may help.

[How mainspar works](how-it-works.md#one-decision-at-a-time) explains what each step does.

## Try other values

To overrule a dimension, put it in `fixed`. mainspar keeps it and sizes the rest of the aircraft around it. `sweep` does this for a list of studies:

```python
from dataclasses import replace

from mainspar import sweep

spans = (1.4, 1.6, 1.8, 2.0)
aircraft = sweep([replace(study, fixed={"wing_span": span}) for span in spans], concept)
for span, one in zip(spans, aircraft):
    print(f"{span} m  {one.takeoff_mass:.3f} kg")
```

```
1.4 m  2.496 kg
1.6 m  2.480 kg
1.8 m  2.477 kg
2.0 m  2.484 kg
```

You can fix any name in `best.unknowns` except `payload_mass` and `distance`, which belong to the mission. The studies can also differ in the mission, the style, or the rules, which gives you a trade study over distance or stall speed. `sweep` starts each search from the aircraft before it, so put similar studies next to each other.

`evaluate` answers a different question. It changes a dimension and nothing else, and its requirements tell what the aircraft then misses:

```python
stretched = study.evaluate(concept, best.unknowns | {"wing_span": 1.9})
for requirement in stretched.requirements:
    if requirement.excess > 1e-3:
        print(requirement.name, f"{requirement.excess:.3f}", requirement.measure)
```

## Choose an airfoil

Without an airfoil of yours, sizing chooses the camber and the thickness of a NACA four-digit airfoil. To use a published one, download its coordinate file, for example from the [UIUC airfoil database](https://m-selig.ae.illinois.edu/ads/coord_database.html). `airfoils` sizes the aircraft with each candidate and ranks them. It takes a few seconds for each one.

```python
from pathlib import Path

from mainspar import Airfoil

candidates = [Airfoil.read(path) for path in Path("airfoils").glob("*.dat")]
found = study.airfoils(concept, candidates)

for own in found.ranked:
    print(f"{own.name:24}{own.merit:.3f} kg  {'tie' if own.ties else ''}")
for name, reason in found.not_judged.items():
    print(f"{name:24}not judged: {reason}")
```

The best airfoil depends on the aircraft. One with little drag can still lose, because a wing with less greatest lift needs more area to meet the stall speed.

Airfoils that tie are too close for mainspar to separate. To choose between them:

1. Look in `points` for the lift coefficient and the Reynolds number of the wing in cruise and at the stall.
2. Compare the drag and the greatest lift at those points in a wind tunnel report, such as the [UIUC low-speed airfoil tests](https://m-selig.ae.illinois.edu/pd.html).
3. Compare `merit_when_rough`. An airfoil that loses little on a rough surface forgives a wing that is not perfectly smooth.

An airfoil that is not judged may be good or bad. Its camber or thickness is outside the range of the models, or the airfoil network is not sure about it. The network is often unsure about airfoils with a flap down, so a concept with flaps leaves more airfoils out.

Then give the study the airfoil that you chose. Every method uses it, and sizing leaves its camber and thickness alone.

```python
from dataclasses import replace

chosen = replace(study, airfoil=Airfoil.read("airfoils/sa7038.dat"))
best = chosen.size(concept)
```

### Change an airfoil

`custom_airfoil` changes the outline of the chosen airfoil a little to suit this one aircraft. It takes a minute or two. Give it the other airfoils that you would use, so that the new shape has to beat them too.

```python
custom = chosen.custom_airfoil(concept, rivals=[Airfoil.read("airfoils/sd7037.dat")])

print(f"{custom.start_merit:.3f} kg before, {custom.merit:.3f} kg after")
if custom.against:
    print("keep the published airfoil:", "; ".join(custom.against))
else:
    custom.airfoil.write("custom.dat")
```

Most published airfoils are hard to beat, so `against` often has a reason to keep the one that you have. A new shape has no wind tunnel test. Build a short piece of the wing or run a second program before you rely on it.

For the same reason, `custom.airfoil` has a `lift_limit`, which holds its greatest lift to that of the airfoil that you started from. A coordinate file has no place for this limit. Set it again when you read the file:

```python
airfoil = replace(Airfoil.read("custom.dat"), lift_limit=chosen.airfoil)
```

## Turn the aircraft into parts

Sizing works with any skin thickness and with a number of ribs that need not be whole. `build` turns an aircraft into parts that you can make. It takes the skin and the web from stock, gives each spar cap a width and a height, and puts the ribs at equal distances. The body becomes a shell with formers, or four longerons with posts and diagonals. Then `build` sizes the aircraft again with the masses of these parts.

```python
built = study.build(concept, best)

print(f"{best.takeoff_mass:.3f} kg before, {built.aircraft.takeoff_mass:.3f} kg with real parts")
for line, mass in built.masses.items():
    print(f"{line:26}{mass * 1000:7.1f} g")
print(f"{built.wing.ribs} ribs, {built.wing.rib_spacing * 1000:.1f} mm apart")
```

```
2.477 kg before, 2.450 kg with real parts
wing spar                    30.1 g
wing nose box               190.1 g
wing ribs                    18.1 g
horizontal tail spar          4.5 g
horizontal tail sheeting      5.8 g
horizontal tail ribs          1.3 g
vertical tail spar            2.4 g
vertical tail sheeting        4.0 g
vertical tail ribs            1.1 g
body longerons               29.2 g
body posts and diagonals     26.6 g
boom                         43.0 g
body firewall and bulkhead   40.2 g
body wing and gear mounts    59.4 g
body floor                   13.0 g
landing gear                158.8 g
25 ribs, 72.6 mm apart
```

`built.aircraft` meets every requirement of the study with these parts. Its span and chord can differ a little from those of `best`, so work with `built.aircraft` from here on.

`write` saves every part as a solid in one STEP file, which most CAD programs open:

```python
built.write("aircraft.step")
built.wing.write("wing.step")
```

The first file has the whole aircraft, and the second only the wing. `built.tail` and `built.body` have a `write` of their own. The wing has the [shape to build](#get-the-shape-to-build), with its washout and its lower tips. The battery, the payload, the avionics, and the motors are plain boxes and cylinders, which show where they go.

You add the covering, the leading and trailing edges, the control surfaces, the propellers, and the joints yourself.

## Size for a score

The best aircraft is the lightest one, unless you say otherwise. A `Score` is a formula of your own, where more is better. This study looks for the longest flight with a takeoff mass of up to 3 kg:

```python
from mainspar import Score

longest = replace(
    study,
    mission=replace(study.mission, max_takeoff_mass=3.0, time_limit=24 * 3600),
    score=Score(lambda flown: flown.flight_time, distance=(10e3, 500e3)),
)
endurance = longest.size(concept)
```

The formula takes a [`Flown`](reference.md#flown), which holds the masses, distance, time, energy, and wing size of an aircraft. Three things make a score work:

- **Open what the score should choose.** `distance` and `payload_mass` in the `Score` are ranges to search. Without them, the aircraft flies the values in the mission.
- **Set a limit.** More battery always flies longer, so a score like this one needs `max_takeoff_mass` or `max_wing_span`.
- **Keep the formula smooth and above zero.** The search follows its slope. Use the distance and not the number of whole laps.

Every other method uses the score too. `contender.merit` is then the score instead of the takeoff mass.

## Find out what matters

`sensitivities` tells how much the result changes when one input changes and the design adapts to it:

```python
for sensitivity in study.sensitivities(concept, best)[:5]:
    print(f"{sensitivity.per_percent * 1000:+5.1f} g for 1% more {sensitivity.name}")
```

```
-17.7 g for 1% more stall speed
+12.5 g for 1% more payload mass
+11.1 g for 1% more distance
 +9.6 g for 1% more allowance.as_built
 -8.9 g for 1% more max_lift.wing
```

The list covers the mission, the avionics, the rules, and the uncertain inputs of the models. Use it to decide which requirement to argue about, and which part or measurement to spend time on. The numbers hold for small changes. For a large one, size the aircraft again.

## Use better numbers

When you have weighed a part, measured the drag, or run a slower and more exact program, give mainspar the number. It corrects its model to agree, and the rest of the aircraft adapts.

```python
corrected = study.corrected(concept, best, {"wing": 0.38, "drag": 2.7}, source="workshop")
second = corrected.size(concept)
```

The numbers belong to the aircraft that you pass, here `best`. You can correct these quantities:

| Name | Quantity |
|---|---|
| `"drag"` | Drag of the whole aircraft in cruise, in newtons |
| `"body drag"` | Drag of the body in cruise without its booms, in newtons. Give this or `"drag"`, not both |
| `"stall lift"` | Most lift that the aircraft makes at the stall speed, in newtons |
| `"energy"` | Energy that the flight takes out of the battery, in joules, in level flight at the cruise airspeed |
| `"wing bending stiffness"` | How stiff the wing is in bending, as a multiple of what mainspar calculates for the same parts without corrections |
| `"wing twist stiffness"` | How stiff the wing is in twist, as a multiple of what mainspar calculates for the same parts without corrections |
| `"wing strength"` | The lift at which the first part of the wing fails, as a multiple of what the formulas give for the same parts |
| `"wing skin"`, `"wing"`, or another name from `best.masses` | Mass of one part, or of all parts whose names start with that word, in kilograms |

`second` is a slightly different aircraft, so its true numbers differ a little too. Measure or calculate them again, and correct again, until the aircraft stops changing.

When a program can work out the numbers, `refine` does the rounds for you:

```python
def better(study, aircraft):
    return [{"drag": my_drag_program(own)} for own in aircraft]

rounds, corrected = study.refine(concept, better, source="my program")
```

In each round, `better` gets a list of aircraft and returns numbers for each of them, so your program can work on them side by side. The last aircraft in the list is the best one of that round. The others are neighbours with a slightly different wing span, chord, thickness, and airspeed. `refine` leaves out a dimension that you or the airfoil already set. The neighbours show how the correction changes with each dimension, and without them the rounds can settle on the wrong aircraft. Use `along` to choose other dimensions.

If the aircraft still changes after the last round, `refine` raises a `RuntimeError`. Allow more `rounds` then.

## Check with a slower program

mainspar can run two programs that take minutes for what its formulas do in a moment. Install only the one that you want to use:

| Check | Program | What it corrects |
|---|---|---|
| `checks.calculix` | [CalculiX](https://www.calculix.de), a finite element program | Stiffness and strength of the wing |
| `checks.su2` | [SU2](https://su2code.github.io), a flow solver | Drag of the body |

Pass a check to `refine`:

```python
from mainspar import checks

rounds, corrected = study.refine(concept, checks.calculix, source="CalculiX")
checked = rounds[-1]
```

If the command that starts a program is not `ccx` or `SU2_CFD`, put it in the environment variable `CALCULIX` or `SU2`. On Windows, you can run either one inside Linux with a command that starts with `wsl.exe`.

The body hardly changes with the wing, so one neighbour is enough for its drag:

```python
rounds, corrected = corrected.refine(concept, checks.su2, along=["airspeed"], source="SU2")
```

Know what each check leaves out:

- **CalculiX** takes the materials and the loads from mainspar. It checks the formulas, not your material or your workmanship.
- **SU2** sees a round body with the same section area, alone in the air. It leaves out the wing, the propeller, and the fittings. The edge behind the nose is rounded to a quarter of the body width. Round it on the real body too. A sharp edge there lets the air leave the body, and its drag can triple.

`checks.buckling(corrected, checked)` tells at how many times its ultimate lift the wing buckles. It corrects nothing. It does not see how a skin wrinkles on foam, because the waves are shorter than its elements.

## Test the real aircraft

A test flight tells more than a program, because it includes everything that sticks out of the aircraft. Correct the study with what you find, and size again.

### Measure the drag in a glide

In a steady glide with the motor off, the drag is the weight times the sink speed, divided by the airspeed.

1. Load the aircraft to the takeoff mass of `best`. Drag depends on the mass and on the density of the air, so size `best` for the altitude and the temperature of the test.
2. Fold the propeller or take it off, because a turning one adds drag.
3. Choose a calm morning. Rising air changes the sink speed.
4. Hold the cruise airspeed for at least 30 seconds. Note the height that you lose, the time, and the true airspeed.
5. Fly back the opposite way and do the same. Without an airspeed sensor, take the mean of the two speeds over ground, and the mean of the two heights and times, as one glide.
6. Repeat this until you have about ten glides.

`glide_drag` gives the drag and its 90% range:

```python
from mainspar.checks import Glide, glide_drag

glides = [Glide(84, 40, 18.7), Glide(87, 40, 18.9), Glide(82, 40, 18.6), Glide(86, 40, 19.0)]
drag = glide_drag(2.47, glides)
flown = study.corrected(concept, best, {"drag": drag.value}, source="glide test")
```

Each `Glide` holds the height lost in metres, the time in seconds, and the true airspeed. If the range is too wide for your decision, fly more glides. The range does not cover an error in all of them, such as an airspeed sensor that reads too low.

### Weigh the parts

Weigh each part when it is finished, with its glue, and give its mass under its name in `best.masses`. Weigh the whole wing if you cannot weigh its parts apart.

### Measure the power in level flight

Fly level at the cruise airspeed, and note the power that leaves the battery in watts. Compare it with what mainspar expects:

```python
measured = 98.0
expected = best.performance.cruise_power.battery_power + study.avionics.power
energy = best.performance.energy_used * measured / expected
flown = flown.corrected(concept, best, {"energy": energy}, source="power test")
```

A thrust stand cannot replace this test. Its propeller stands in still air, where it does not work as it does in cruise.

### Discharge the battery

Discharge the battery at the current of the cruise, and note its energy in joules for each kilogram of battery. The example has a battery that gives 850 kJ/kg:

```python
power = best.performance.cruise_power
share = power.battery_power / (power.battery_power + power.losses.battery)
battery = best.performance.stored_energy * share / 850e3
flown = flown.corrected(concept, best, {"battery": battery}, source="discharge test")
```

Your test shows only the energy that leaves the battery. `share` leaves out the part that turns into heat inside it, which mainspar counts as stored.

## Use mainspar from Rust

The Python package is a thin layer over the Rust library, and both give the same results. The crate is not on crates.io. Clone the repository next to your project and add it to your `Cargo.toml`:

```toml
[dependencies]
mainspar = { path = "../mainspar" }
```

Build with `--release`. Without optimization, a study takes many times longer.

Start from one of the examples. They share the brief in `examples/common/mod.rs`.

| Example | What it does |
|---|---|
| `deliver_2kg` | Sizes one concept |
| `compare_concepts` | Compares four concepts, and prints what drives the order |
| `corrections` | Sizes one concept, then again with a weighed wing and a measured drag |

```
cargo run --release --example compare_concepts
```

The functions have other names than in Python:

| Python | Rust |
|---|---|
| `Study` | `sizing::Brief` |
| `Study.solve` | `study::compare` |
| `Study.size`, `sweep`, `Study.evaluate` | `sizing::size`, `sizing::sweep`, `sizing::evaluate` |
| `Study.airfoils`, `Study.custom_airfoil` | `study::airfoils`, `study::custom_airfoil` |
| `Study.steps` | `steps::walk` |
| `Study.build` | `parts::build` |
| `Study.sensitivities` | `study::sensitivities` |
| `Study.corrected`, `Study.refine` | `Brief::correct`, `corrections::refine` |
| `Study.score` | `Brief::goal`, with `goal::Goal::Highest` |

For the documentation of every type, run `cargo doc --open` in the repository.

### Change a material

Rust also lets you change the materials, allowances, and stock sizes in `data/materials.toml`. Insert your own estimate, with its 90% range, before you size the aircraft:

```rust
brief.properties.insert(
    "foam.density".to_owned(),
    Estimate { value: 32.0, low: 31.0, high: 33.0 },
)?;
```

Use a name from the file. `insert` gives back the property that it replaced, and `None` for a name that the file does not have. `foam.density` is the `density` line under `[foam]`. A narrower range than the one in the file also narrows the range of the takeoff mass.

The thicknesses of the wing skin in the file do not change the wing that `size` finds, because `wing_skin` is one of the unknowns. To choose the thickness yourself, fix `wing_skin`.
