# How mainspar works

mainspar finds the lightest aircraft of each concept that flies the mission. Then it compares the concepts, and takes into account what is not known about each of them.

## Size one concept

A small aircraft is a loop. A heavier battery needs a larger wing, the larger wing has more drag, and more drag needs a heavier battery. mainspar gives the whole loop to an optimizer. The optimizer changes 20 numbers together, such as the wing span, airfoil thickness, propeller diameter, battery mass, and airspeed. It looks for the lowest takeoff mass that meets every requirement.

The requirements come from three places:

- **Your mission:** stall speed, arrival in time, climb rate, and battery energy.
- **Physics and the parts:** the lift holds up the sum of the masses, the thrust equals the drag, and the motor and battery stay within their limits.
- **The design rules:** stability, tail size, loads, and the size of the propeller next to the body.

The search starts from several points, because one search can stop at an aircraft that is not the lightest. The points are the same every time, so the same brief gives the same answer.

## The models

| Model | Method |
|---|---|
| Lift and induced drag | A vortex lattice of the wing and the tail, in trim ([Zephyr](https://github.com/chrislupp/Zephyr)) |
| Airfoil drag and greatest lift | A neural network that stands in for the airfoil program XFoil ([Bora](https://github.com/chrislupp/Bora), a port of [NeuralFoil](https://github.com/peterdsharpe/NeuralFoil)). A fit to wind tunnel tests corrects the greatest lift |
| Stall | The wing stalls when the first section along its span reaches its greatest lift |
| Body drag | Handbook formulas for a streamlined body, and a share of drag for fittings |
| Weight | The flight loads size the wing spar, and the tail loads size the boom. Most other parts have stock sizes, such as those on the drawings of small aircraft. Glue and landing gear are shares of mass |
| Propeller | Blade strips with the chord of the APC Thin Electric propellers |
| Motor, speed controller, and battery | A circuit with constants that follow from the mass of each part. The constants are fitted to parts that you can buy |

The numbers behind the models are in `data/`, and [each one names its source](data-sources.md).

## Compare concepts

Early in a design, much is uncertain. The builder can use more glue than planned, and a battery can hold less energy than its label says. Each uncertain input has a best estimate and a 90% range. mainspar moves each input to both ends of its range and sizes the aircraft again. The changes combine into the 90% range of the takeoff mass.

Concepts share most of their uncertainty. A battery that holds less energy makes all of them heavier, so it changes their order very little. For this reason, mainspar moves a shared input in all concepts at once, and counts only the change in the difference between them. Some inputs are not shared. Concepts with one motor and with two motors have different propellers, so the uncertainty of each propeller moves alone.

The comparison has one of these results:

- **A winner:** the lead of the lightest concept is at least 1% of its mass, even at the low end of the range.
- **A tie:** the low end of the lead is smaller than that. Any of the concepts that tie may be the lightest.
- **No clear winner:** a concept does not fly the mission at the best estimate, but may fly it after all.

mainspar also gives the cost of each requirement. That is the change of takeoff mass when the requirement changes a little and the design adapts. It shows how much mass you save when you relax a requirement.

## What release 0.1 covers

This release covers the following aircraft:

- battery aircraft with a fixed wing, one body, and a tail on a boom
- one motor in the nose, or two on the wing
- a wing with or without plain flaps
- a horizontal tail with a fin, or a V tail
- wood or composite construction
- takeoff masses from about 1 to 17 kg

These subjects are not part of release 0.1:

- takeoff and landing distance, turns, and descent
- loss of a motor in flight
- vertical takeoff
- loss of battery capacity from cold, age, or high current
- the choice of a motor, battery, or propeller from a catalogue, because these parts can have any size
- cost, noise, and ease of building
