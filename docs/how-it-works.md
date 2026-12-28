# How mainspar works

mainspar finds the best aircraft of each concept that flies the mission. It can do so in one search, or one decision at a time. It can then compare the concepts, and takes into account what is not known about each of them.

## Size one concept

A small aircraft is a loop. A heavier battery needs a larger wing, the larger wing has more drag, and more drag needs a heavier battery. mainspar gives the whole loop to an optimizer. The optimizer changes 20 numbers together, such as the wing span, airfoil thickness, propeller diameter, battery mass, and airspeed. It looks for the lowest takeoff mass, or the highest score, that meets every requirement.

The requirements come from three places:

- **Your mission:** stall speed, arrival in time, climb rate, and battery energy.
- **Physics and the parts:** the lift holds up the sum of the masses, the thrust equals the drag, and the motor and battery stay within their limits.
- **The design rules:** stability, tail size, loads, and the size of the propeller next to the body.

The search starts from several points, because one search can stop at an aircraft that is not the best. The points are the same every time, so the same brief gives the same answer.

## Arrive at an aircraft step by step

A single search gives an answer and no reasons. The steps give the reasons. They start from the range equation of an electric aircraft:

```
range = energy per kilogram of battery × efficiency × lift over drag × battery share of the mass / g
```

Each step replaces a guess in this equation by something calculated:

1. Guesses for lift over drag, efficiency, and empty mass tell whether the mission can close at all.
2. A drag estimate replaces the guess for lift over drag, and chooses the airspeed. The stall speed then sets the wing area.
3. The models work out the first whole aircraft, part by part. Its drag, losses, and masses replace the other guesses.
4. The wing span, airspeed, airfoil thickness, camber, taper, and tail arm are decided one after another. Each is tried at several values. For each value, mainspar sizes the rest of the aircraft again, so the propeller, motor, battery, and wing chord always fit. The best value stays.
5. The steps go around, with values closer together, until a round changes nothing.

At the end, the optimizer solves everything together. The steps give the difference between the two aircraft, so you can see whether they agree.

The record holds every value that was tried, with its whole aircraft. If you disagree with a decision, fix that dimension and take the steps again.

## What makes an aircraft the best

Without a score, the best aircraft is the one with the lowest takeoff mass. With a score, it is the one with the highest value of your formula. The formula can use the takeoff mass, payload mass, distance, flight time, airspeed, energy, and size of the wing. An aircraft that misses a requirement has no score.

A mission has one payload mass and one distance. A score can open a range for each of them, and then the search chooses them too.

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

## Correct the models

The models are fast, so a search can use them thousands of times. A test, a scale, or a slower program knows one design better. You give mainspar the better number for that design. mainspar works out its own number for the same design, and multiplies its model by the ratio everywhere.

The next aircraft is a different design, so its better numbers are a little different. After a few rounds the aircraft stops changing, and the better numbers are those of the aircraft itself.

One ratio makes the numbers right, but not the way that they change with the dimensions. An aircraft can then settle in the wrong place. Better numbers for a few designs next to the aircraft, such as one with a shorter wing, correct that too.

## Compare concepts

Early in a design, much is uncertain. The builder can use more glue than planned, and a battery can hold less energy than its label says. Each uncertain input has a best estimate and a 90% range. mainspar moves each input to both ends of its range and sizes the aircraft again. The changes combine into the 90% range of the takeoff mass or the score.

Concepts share most of their uncertainty. A battery that holds less energy makes all of them heavier, so it changes their order very little. For this reason, mainspar moves a shared input in all concepts at once, and counts only the change in the difference between them. Some inputs are not shared. Concepts with one motor and with two motors have different propellers, so the uncertainty of each propeller moves alone.

The comparison has one of these results:

- **A winner:** the lead of the best concept is at least 1%, even at the low end of the range.
- **A tie:** the low end of the lead is smaller than that. Any of the concepts that tie may be the best.
- **No clear winner:** a concept does not fly the mission at the best estimate, but may fly it after all.

mainspar also gives the sensitivity to each number that went in. That is the change of the takeoff mass or the score when the number changes a little and the design adapts. It shows what you gain when you relax a requirement, and which uncertain input is worth a test.

## What release 0.15 covers

This release covers the following aircraft:

- battery aircraft with a fixed wing, one body, and a tail on a boom
- one motor in the nose, or two on the wing
- a wing with or without plain flaps
- a horizontal tail with a fin, or a V tail
- wood or composite construction
- takeoff masses from about 1 to 17 kg

These subjects are not part of release 0.15:

- takeoff and landing distance, turns, and descent
- loss of a motor in flight
- vertical takeoff
- loss of battery capacity from cold, age, or high current
- the choice of a motor, battery, or propeller from a catalogue, because these parts can have any size
- cost, noise, and ease of building
