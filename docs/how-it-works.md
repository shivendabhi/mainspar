# How mainspar works

A small aircraft is a loop. A heavier battery needs a larger wing, a larger wing has more drag, and more drag needs a heavier battery. You cannot size one part and then the next, because each part depends on all the others. This page explains how mainspar closes that loop, which models it uses, and how it compares concepts.

## Close the loop

mainspar describes an aircraft by 21 numbers, such as the wing span, the airfoil thickness, the propeller diameter, the battery mass, and the cruise airspeed. Every other dimension follows from these. Given the 21 numbers, the models work out the lift, drag, power, energy, and mass, in the order in which an engineer would.

For most sets of numbers the result is not an aircraft that can fly. The lift may not equal the weight, or the battery may be too small. mainspar writes each of these conditions as a requirement. The requirements come from three places:

- **The mission** sets the stall speed, the arrival time, the climb rate, and the energy that the battery must hold.
- **Physics and the parts** demand that the lift carries the sum of the masses, that the thrust equals the drag, and that the motor and battery stay within their limits.
- **The design rules** set the stability, the tail size, the loads, and the size of the propeller next to the body.

An optimizer changes all 21 numbers together until every requirement holds and the aircraft is as light as it can be. Because the requirements close the loop, the models never have to repeat a calculation until it settles. The models also give the slope of every result with respect to every number, so the optimizer knows which way to go instead of trying values at random.

One search can stop at an aircraft that is good but not the best. mainspar therefore starts from 16 different points and keeps the best answer. The points are the same every time, so the same study gives the same aircraft.

## One decision at a time

The optimizer is quick and thorough, but it cannot tell you why the span is 2.4 m. In a design report you have to. The steps reach the aircraft the way that an engineer would argue for it.

They start from the range equation of an electric aircraft:

```
range = energy per kilogram of battery × efficiency × lift over drag × battery share of the mass / g
```

Every term on the right begins as a guess. The steps replace each guess with something calculated:

1. **Can the mission close?** With guesses for the lift over drag, the efficiency, and the empty mass, the equation gives the battery share. If the battery and the empty mass leave nothing for the payload, no detail will save the design.
2. **How fast?** A drag estimate replaces the guess for lift over drag. mainspar tries the slowest airspeed that the mission allows and five faster ones, and keeps the lightest.
3. **What does a whole aircraft look like?** The stall speed gives the wing area, and a guessed aspect ratio gives the span. The models then size every part of this first aircraft. Its drag, losses, and masses replace the remaining guesses.
4. **Which shape is best?** The span, airspeed, airfoil thickness, skin thickness, camber, taper, and tail arm are settled one after another. Each is tried at up to four values around the current one, and the best stays.
5. **Does it still hold?** A longer tail arm can change the best span, so the steps go around again with values closer together. They stop when a round changes almost nothing.

At every value in steps 4 and 5, mainspar sizes the rest of the aircraft again. The propeller, motor, battery, and wing chord always fit the shape. This matters most for the span. A longer wing has less induced drag, but its spar is heavier, so a comparison of drag alone would always choose too long a wing.

At the end, the optimizer solves everything together as a check. If both ways lead to the same aircraft, the record of the steps is a true account of why it looks as it does. If you disagree with one of the decisions, fix that dimension and run the steps again.

## What counts as best

Without other instructions, the best aircraft is the lightest. Takeoff mass is a good stand-in for cost and difficulty, and it needs no weighing of one goal against another.

A mission often has a goal of its own, such as contest points, area mapped, or hours in the air. You can write that goal as a score, and the optimizer then looks for the highest score. A score can also leave the payload mass or the distance open. The search then chooses how much to carry and how far, together with the shape of the aircraft.

## The models

A search works out thousands of aircraft, so each model has to be fast. The methods below keep the physics that shapes a small aircraft and leave out the detail that a slower program would add.

| Subject | Method |
|---|---|
| Lift, trim, and induced drag | A vortex lattice of the wing and tail, from [Zephyr](https://github.com/chrislupp/Zephyr) |
| Airfoil drag and greatest lift | [Bora](https://github.com/chrislupp/Bora), a port of [NeuralFoil](https://github.com/peterdsharpe/NeuralFoil). It is a neural network trained on the airfoil program XFoil. A fit to wind tunnel tests corrects the greatest lift |
| Stall | The wing stalls when the first section along its span reaches its greatest lift |
| Body drag | Handbook formulas for a streamlined body, plus a share of drag for fittings |
| Landing gear drag | The front areas of the wheels and struts, with drag coefficients from wind tunnel tests. The struts are long enough to hold the propeller clear of the ground |
| Mass | A sum of parts. The flight loads size [the wing](#the-wing), and the tail loads size the boom. The frame of a wood body and the plates under the wing and the landing gear grow with their loads too. Most other parts use stock sizes. Glue and landing gear are shares of the mass |
| Bend and twist of the wing | A beam for bending, and a closed tube for twist |
| Propeller | Blade strips, with the chord of the APC Thin Electric propellers |
| Motor, speed controller, and battery | An electric circuit. Its constants follow from the mass of each part, with fits to parts that you can buy |

The numbers behind the models are in `data/`, and [each one names its source](data-sources.md).

### The wing

The skin of the wing and its spar share the work. mainspar chooses the skin thickness together with the shape of the wing, and then sizes the spar for the loads.

- **Bending.** The spar and a composite skin bend as one beam, and the spar caps carry what the skin leaves. A cap that gets thinner towards the tip hands its load to the skin next to it. The caps therefore run further out than the bending moment asks for, by 10% of the width of the skin. Camber moves the top of the skin further from the line that the section bends around, which strains it more. The tips may not bend too far.
- **Buckling.** No load that the wing is built for may wrinkle a skin on foam, or buckle a sandwich skin between two ribs. Balsa sheeting buckles early, so it counts as carrying no bending.
- **Twist.** The skin and the web form a closed tube. The air may not twist the wing too far at the highest airspeed, and the airspeed at which the wing would twist off must be well above that.

The aerodynamics work with the shape that the wing has in cruise. mainspar takes the bend and the twist out of that shape, and the result is the shape to build. The air loads therefore do not have to be worked out again for a bent wing.

### Real parts

Sizing needs numbers that change smoothly, so it gives the wing a skin of any thickness and lets a wing have 24.6 ribs. When you ask for parts, mainspar rounds these numbers to what you can buy and cut:

- **Skin and web.** A whole number of layers, or the next balsa sheet.
- **Ribs.** A whole number at equal distances, no farther apart than the usual spacing. Each has a hole in front of the spar and one behind it.
- **Spar caps.** Flat strips of carbon or square sticks of wood. They lie inside the airfoil, so their middles are closer together than the simple formula of the sizing says. The caps get wider until they are as strong and as stiff as the sizing asks for.

Every part is a solid with a volume and a mass. These masses go back into the mass list as [better numbers](#better-numbers), and the aircraft is sized again until it stops changing.

### The airfoil

An airfoil that you choose is one smooth curve above and one below, fitted to its outline. Every model reads the same curves. The network takes them for drag and greatest lift, the lattice for the zero-lift angle and the pitching moment, and the structure for the depth of the spar and the area of the skin.

Airfoils are compared by the whole aircraft and not by one number such as lift over drag. The aircraft adapts to each airfoil, so a thicker one gets credit for a lighter spar, and one with more greatest lift for a smaller wing. Published airfoils often end up close together. The network can be wrong by about 10% in drag and in greatest lift, so mainspar treats a smaller lead as a tie and leaves the choice to wind tunnel data.

The network also reports how sure it is. When the search finds a better aircraft only where the network is not sure, the airfoil is not judged.

A network that searches freely finds shapes that are good only in its own eyes. A changed airfoil therefore stays close to one that people have flown and tested:

- No point of the outline moves by more than 0.5% of the chord.
- The nose keeps its shape, and the sides get no new waves.
- The rear stays at least 90% as thick, so that you can build it.
- The pitching moment grows by about 10% at most.
- The greatest lift counts only up to that of the tested airfoil.
- Drag is the mean of four points around each flight condition, so a shape that is good at a single point gains nothing.

The whole aircraft is sized again for each shape. The new shape is worth it only when it gains more than 15% of the airfoil drag is worth, beats the other airfoils, and still gains with a rough surface.

### Better numbers

A scale, a wind tunnel, or a slower program knows more about one design than these models do. When you give mainspar such a number, it works out its own number for the same design and takes the ratio of the two. The ratio then multiplies the model for every aircraft that it tries. Afterwards the model agrees with your number and still knows how the quantity changes with the shape.

The corrected study leads to a slightly different aircraft, with slightly different true numbers. After a few rounds the aircraft stops changing, and then the numbers are those of the aircraft itself.

A single ratio has a weakness. It puts the model right at one point, but not the way that the model changes around it. If the model understates how the wing mass grows with span, the rounds settle on a wing that is too long. Numbers for a few neighbouring designs, such as one with a shorter wing, correct the slope as well. Far from the designs that you checked, even a good slope is a guess, so a correction changes by a factor of 1.5 at most.

### Checks with other programs

Two checks run a program and hand its answer back as better numbers.

The first builds the wing that mainspar sized out of small elements, with its skin, its web, its spar caps, and its foam or ribs. CalculiX bends it with the ultimate lift and twists it. The strain in each part, divided by the most that mainspar allows there, tells which part fails first. The tenth of the half span next to the root is left out, because the rigid clamp disturbs it. If CalculiX finds the wing weaker than the formulas do, mainspar makes the caps and the web thicker. If it finds the wing stronger, they stay as they are, because one place with strength to spare says little about the others.

The second puts the body into a flow of air in SU2. A round body needs only a flat slice of mesh, so a run takes about a minute. A box has more outside surface than a round body with the same section area, and its drag is taken to grow with its perimeter.

## Compare concepts

Early in a design you do not know how much glue the builder will use, or how much energy the battery really holds. Each uncertain input of the models has a best estimate and a 90% range. mainspar moves each input to both ends of its range, lets the design adapt, and records the change. Together, the changes give the 90% range of the takeoff mass or the score.

Overlapping ranges do not make a tie. Concepts share most of what is uncertain. A weaker battery makes all of them heavier and leaves the order almost the same. mainspar moves a shared input in all concepts at once and counts only the change in the difference between them. Other inputs belong to one kind of concept. An aircraft with two motors has different propellers from an aircraft with one, so the uncertainty of each propeller moves alone.

There are three possible answers:

- **A winner** leads by at least 1%, even at the low end of the range of its lead.
- **A tie** means that the low end of the lead is smaller than that, so any of the tied concepts may be the best.
- **An open question** remains when a concept misses the mission at the best estimate but could fly it if one input turned out better. There is no winner then either.

## Sensitivities

A sensitivity is the change of the takeoff mass or the score when one input changes a little and the design adapts. It comes from the slopes that the optimizer already has, so mainspar can give one for every input without sizing the aircraft again. A requirement with room to spare has no effect, and leaves its input out of the list.

## What release 0.5 covers

This release covers these aircraft:

- battery aircraft with a fixed wing, one body, and a tail on a boom
- one motor in the nose, or two on the wing
- a wing with or without plain flaps, and with an airfoil that you choose
- a horizontal tail with a fin, or a V tail
- with or without a fixed landing gear
- wood or composite construction, with the whole aircraft as parts in a STEP file
- takeoff masses from about 1 to 17 kg

It leaves these subjects out:

- joints between parts, doors, and hatches
- takeoff and landing distance, turns, and descent
- loss of a motor in flight
- flutter, fatigue, and the way that a bending wing softens a gust
- control reversal, where a twisting wing cancels the effect of its ailerons
- skins with stiffeners, metal structures, and 3D-printed parts
- vertical takeoff
- loss of battery capacity from cold, age, or high current
- the choice of a motor, battery, or propeller from a catalogue. These parts can have any size
- cost, noise, and ease of building
