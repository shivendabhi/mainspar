# Inputs and results

This page lists what you give to mainspar and what you get back. All quantities are in SI units. The names are those of the Python package. The Rust types have the same fields, except where this page says otherwise.

## Mission

A mission is a flight in one direction at a constant airspeed.

| Input | Unit | Allowed values | Default | Meaning |
|---|---|---|---|---|
| `payload_mass` | kg | 0 or more | | Mass of the payload |
| `payload_size` | m | Above 0 | | Length, width, and height of the payload. The length lies along the body |
| `distance` | m | Above 0 | | Distance over the ground |
| `time_limit` | s | Longer than the climb | | Time for the whole distance, with the climb |
| `headwind` | m/s | 0 or more | | Wind against the aircraft for the whole distance |
| `stall_speed` | m/s | Above 0 | | Highest airspeed at which the aircraft may stall at takeoff mass |
| `climb_rate` | m/s | Above 0 | | Lowest rate of climb at cruise speed |
| `climb_height` | m | 0 or more | | Height that the aircraft climbs after launch |
| `battery_reserve` | | 0 up to 1 | | Share of the battery energy that is left at landing |
| `altitude` | m | -500 to 11,000 | 0 | Height above sea level, for the density of the air |
| `temperature` | K | 200 to 340 | 288.15 | Temperature of the air |
| `max_takeoff_mass` | kg | Above 0 | `None` | Highest takeoff mass. `None` is no limit |
| `max_wing_span` | m | Above 0 | `None` | Longest wing span. `None` is no limit |

The distance must be at least as long as the climb covers at the lowest cruise airspeed.

In Rust, `Mission` has no defaults, and `payload` holds the `mass` and the `size`.

## Concept

| Input | Values | Default | Meaning |
|---|---|---|---|
| `name` | Text | | Name in the results. Each concept needs its own |
| `flaps` | `True`, `False` | | Whether the wing has plain flaps that the aircraft lowers to fly slowly |
| `motors` | `1`, `2` | | One motor in the nose, or two on the wing |
| `tail` | `"conventional"`, `"vee"` | `"conventional"` | A horizontal tail with a fin, or a V tail |

In Rust, `study::Entry` holds the name, and `design::Concept` holds the fields `lift`, `motors`, and `tail`.

## Style

The style tells how the aircraft is built. It holds for every concept in the study.

| Input | Value | Construction |
|---|---|---|
| `wing` | `"wood-ribs"` | Wood spar and wood ribs under film |
| | `"carbon-spar-ribs"` | Carbon spar, a sandwich box at the nose of the wing, and wood ribs under film |
| | `"shell"` | Composite skin that carries load, over a foam core |
| `tail` | `"film"` | Open wood frame under film |
| | `"shell"` | Composite skin over a foam core |
| `body` | `"wood-frame"` | Wood truss under film, with plywood where loads enter |
| | `"shell"` | Moulded composite shell with plywood frames |
| `landing_gear` | `True`, `False` | Whether the aircraft has landing gear. Its mass is a share of the takeoff mass |

## Avionics

| Input | Unit | Meaning |
|---|---|---|
| `mass` | kg | Mass of the autopilot, radio, servos, and wiring |
| `power` | W | Power that the avionics draw for the whole flight |
| `flap_mass` | kg | Mass of the extra servos and hinges for flaps. Concepts without flaps do not use it |

## Study

| Input | Unit | Allowed values | Default | Meaning |
|---|---|---|---|---|
| `mission` | | | | A `Mission` |
| `concepts` | | | `()` | The concepts that `solve` compares |
| `style` | | | | A `Style` |
| `avionics` | | | | An `Avionics` |
| `battery_voltage` | V | Above 0 | | Voltage of the full battery with no current |
| `rules` | | | `Rules()` | The design rules in the next section |
| `score` | | | `None` | A [`Score`](#score). `None` looks for the least takeoff mass |
| `fixed` | | In the range of the models | `{}` | [Unknowns](#unknowns) that sizing must keep, by name |
| `corrections` | | | `()` | Better numbers, which `corrected` adds |
| `starts` | | 1 to 1000 | 16 | Number of points from which the optimizer starts. More starts take longer, and are less likely to miss the best aircraft |

These are the methods of a study:

| Method | Result |
|---|---|
| `solve()` | A [`Result`](#result), with every concept |
| `size(concept)` | An [`Aircraft`](#aircraft), or a `NoAircraft` with the requirements in the way in `limiting` |
| `evaluate(concept, design)` | The `Aircraft` with the unknowns `design` on the mission of the study, whether it meets the requirements or not |
| `steps(concept, guesses)` | [`Steps`](#steps) |
| `sensitivities(concept, aircraft)` | A list of [`Sensitivity`](#sensitivity). It is `None` when the mass or the score does not change smoothly |
| `corrected(concept, design, numbers, source)` | A new study with better numbers for one design |
| `refine(concept, numbers, along, rounds, source)` | The aircraft of each round, and the corrected study |

The function `sweep(studies, concept)` sizes one aircraft for each study.

In Rust, `sizing::Brief` holds these inputs, and `starts` is an argument. The brief also has [`properties`](guide.md#change-a-property).

## Score

| Input | Unit | Default | Meaning |
|---|---|---|---|
| `formula` | | | Function that takes a [`Flown`](#flown) and gives a number above zero. More is better |
| `payload_mass` | kg | `None` | Lowest and highest payload mass to try. `None` keeps the one in the mission |
| `distance` | m | `None` | Lowest and highest distance to try. `None` keeps the one in the mission |

## Rules

The rules are the margins of the design. You can leave out any of them. The defaults are assumptions for small aircraft.

| Input | Unit | Default | Meaning |
|---|---|---|---|
| `static_margin` | | 0.05 | Lowest distance from the centre of gravity to the neutral point, divided by the mean chord of the wing |
| `manoeuvre_factor` | | 3.8 | Lift in a manoeuvre, divided by weight. The default is that of the former FAR 23 normal category |
| `gust_speed` | m/s | 9 | Speed of a sharp vertical gust |
| `safety_factor` | | 1.5 | Ultimate load divided by limit load |
| `landing_factor` | | 4 | Load that a hard landing puts on the tail, divided by the weight of the tail |
| `stall_margin` | | 1.3 | Lowest cruise airspeed, divided by the stall speed of the mission |
| `speed_margin` | | 1.25 | Highest airspeed that the structure is built for, divided by the cruise airspeed |
| `tail_volume` | | 0.5 | Area of the horizontal tail times tail arm, divided by wing area times mean chord |
| `fin_volume` | | 0.04 | Area of the fin times tail arm, divided by wing area times wing span |
| `boom_slope` | rad | 0.02 | Largest angle that the tail boom bends through under load |
| `tail_max_lift` | | 0.8 | Largest lift coefficient of the tail, up or down |
| `propeller_to_body` | | 2 | Lowest diameter of a propeller on the nose, divided by the mean of the width and height of the body |
| `tail_cone` | | 2 | Lowest length of the body behind the payload, divided by its width or height, whichever is larger |
| `tip_speed` | m/s | 170 | Highest speed of the propeller tips |

The tail arm is the distance from the quarter chord of the wing to that of the tail. For a V tail, the tail volume and the fin volume are those of the horizontal tail and the fin that it replaces. A V tail needs a fin volume of at least 0.004 times the tail volume.

## Result

`Study.solve()` returns a `Result`.

| Field | Meaning |
|---|---|
| `winner` | Name of the best concept. It is `None` when other concepts tie with it, when no concept flies the mission, or when a concept that failed may fly it after all |
| `ranked` | A `Contender` for each concept that flies the mission, from the best to the worst |
| `failed` | A `Failure` for each concept that does not fly the mission |

### Contender

| Field | Meaning |
|---|---|
| `name` | Name of the concept |
| `aircraft` | The best [`Aircraft`](#aircraft) of the concept |
| `merit` | Takeoff mass in kg, or the score, as an `Estimate` |
| `behind` | How much worse `merit` is than that of the best concept, as an `Estimate` |
| `ties` | Whether the concept ties for the first place |
| `drivers` | The uncertain inputs that move `behind`, from the largest change to the smallest. Each has the name `input`, and the change with the input `at_low` and `at_high` |
| `sensitivities` | A list of [`Sensitivity`](#sensitivity), or `None` |

An `Estimate` has a best estimate `value`, and the ends `low` and `high` of its 90% range. When the concept may not be able to fly the mission, the `high` end of the mass is infinite, or the `low` end of the score is zero.

### Failure

| Field | Meaning |
|---|---|
| `name` | Name of the concept |
| `limiting` | The [requirements](#requirements) that the closest aircraft misses. It is empty when the search found no aircraft at all |
| `flies_with` | The uncertain inputs that let the concept fly, each alone at one end of its range |

## Aircraft

| Field | Meaning |
|---|---|
| `takeoff_mass` | In kg |
| `masses` | Mass of each part in kg, by name. The masses add up to the takeoff mass |
| `parts` | The same parts, each with `name`, `mass`, `position` behind the nose, to the right, and up, and the `source` of a mass that the models did not calculate |
| `unknowns` | The numbers that sizing found, by [name](#unknowns) |
| `flown` | A [`Flown`](#flown) |
| `design` | The dimensions of the wing, tail, body, motor, propeller, and battery, such as `design.wing.surface.span` |
| `performance` | Lift, drag by source, static margin, stall, and the power system in cruise and in the climb, such as `performance.drag.induced` |
| `cruise` | The air, airspeed, and angles in cruise |
| `requirements` | Every [requirement](#requirements), and how much room is left |
| `controlling` | Names of the requirements with no room left |
| `at_model_limit` | Names of the unknowns that stopped at the edge of what the models cover |

To see every field of `design`, `performance`, and `cruise` with its unit, read the documentation of the Rust types `Design`, `Performance`, and `Flight`. The names are the same.

### Flown

`Flown` is what a score can use.

| Field | Unit | Meaning |
|---|---|---|
| `takeoff_mass` | kg | Takeoff mass |
| `payload_mass` | kg | Mass of the payload |
| `distance` | m | Distance over the ground |
| `flight_time` | s | Time for the whole distance |
| `airspeed` | m/s | Airspeed in cruise |
| `energy_used` | J | Energy that the flight takes out of the battery |
| `stored_energy` | J | Energy of the full battery |
| `wing_span` | m | Wing span |
| `wing_area` | m² | Wing area |

### Unknowns

These are the numbers that sizing finds. Every other dimension follows from them. You can fix all but the last two.

| Name | Unit | Meaning |
|---|---|---|
| `airspeed` | m/s | Airspeed in cruise |
| `angle` | rad | Angle of attack of the wing root in cruise |
| `tail_angle` | rad | Angle of the tail to the wing root in cruise |
| `cruise_shaft_speed`, `climb_shaft_speed` | rad/s | Speed of the propeller shaft |
| `wing_span` | m | Wing span |
| `wing_chord` | m | Chord at the wing root |
| `wing_taper` | | Tip chord divided by root chord |
| `wing_thickness` | | Airfoil thickness divided by chord |
| `wing_camber` | | Height of the camber line divided by chord |
| `wing_x` | m | Distance of the wing quarter chord behind the nose |
| `tail_arm` | m | Distance from the wing quarter chord to the tail quarter chord |
| `tail_span` | m | Span of the horizontal tail. For a V tail, that of the horizontal tail that it replaces |
| `body_length` | m | Length of the body |
| `boom_diameter` | m | Diameter of the tail boom at its front end |
| `motor_mass` | kg | Mass of one motor |
| `torque_constant` | N m/A | Torque of one motor for each ampere |
| `propeller_diameter` | m | Diameter of a propeller |
| `propeller_pitch` | | Pitch divided by diameter |
| `battery_mass` | kg | Mass of the battery |
| `payload_mass`, `distance` | kg, m | Those of the mission, unless a score opens a range |

## Sensitivity

| Field | Meaning |
|---|---|
| `name` | A number from the table below, or an uncertain input of the models, such as `battery.energy_per_mass` |
| `unit` | Unit of the number. It is empty for a ratio |
| `value` | Value of the number in the study |
| `per_unit` | Change of the takeoff mass or the score for one more unit |
| `per_percent` | Change when the number is 1% larger |

A number that changes nothing is left out. The altitude, the temperature, and the size of the payload are not in the list.

| Name | Input |
|---|---|
| `payload mass` | `payload_mass` |
| `distance` | `distance` |
| `time limit` | `time_limit` |
| `headwind` | `headwind` |
| `stall speed` | `stall_speed` |
| `climb rate` | `climb_rate` |
| `climb height` | `climb_height` |
| `battery reserve` | `battery_reserve` |
| `takeoff mass limit` | `max_takeoff_mass` |
| `wing span limit` | `max_wing_span` |
| `avionics mass` | `avionics.mass` |
| `avionics power` | `avionics.power` |
| `flap mass` | `avionics.flap_mass` |
| `battery voltage` | `battery_voltage` |
| `static margin` | `static_margin` |
| `manoeuvre load` | `manoeuvre_factor` |
| `gust speed` | `gust_speed` |
| `safety factor` | `safety_factor` |
| `landing load` | `landing_factor` |
| `stall margin` | `stall_margin` |
| `speed margin` | `speed_margin` |
| `tail volume` | `tail_volume` |
| `fin volume` | `fin_volume` |
| `boom slope` | `boom_slope` |
| `greatest tail lift` | `tail_max_lift` |
| `propeller over body width` | `propeller_to_body` |
| `tail cone length` | `tail_cone` |
| `propeller tip speed` | `tip_speed` |

## Steps

| Field | Meaning |
|---|---|
| `closure` | The range equation with nothing but guesses, as a `Sketch` |
| `airspeeds` | A `Sketch` with a drag estimate for each airspeed that was tried |
| `first` | The first aircraft that the models worked out. It is `None` when no sketch closes |
| `decisions` | The decisions in order. Each has a `name`, its `trials`, the place `chosen` among them, and the best `aircraft` |
| `last` | The aircraft that the steps arrive at |
| `together` | The aircraft from solving everything together |
| `gap` | How much heavier `last` is than `together`, as a share. With a score, how much higher the score of `together` is |

A `Sketch` has an `airspeed`, `lift_to_drag`, `battery_share`, and `takeoff_mass`. The takeoff mass is `None` when the mission does not close.

`guesses` replaces any of these assumptions:

| Guess | Default | Meaning |
|---|---|---|
| `lift_to_drag` | 12 | Lift divided by drag in cruise, for the first sketch |
| `efficiency` | 0.6 | Thrust times airspeed, divided by the power from the battery |
| `empty_share` | 0.35 | Mass without battery, payload, and avionics, divided by takeoff mass |
| `max_lift` | 1.3 | Lift coefficient of the wing at the stall |
| `zero_lift_drag` | 0.025 | Drag coefficient without lift |
| `span_efficiency` | 0.8 | Induced drag of an elliptic lift distribution, divided by that of the aircraft |
| `aspect_ratio` | 10 | Aspect ratio of the wing |
| `wing_thickness` | 0.12 | Airfoil thickness divided by chord |
| `wing_camber` | 0.03 | Height of the camber line divided by chord |
| `wing_taper` | 0.7 | Tip chord divided by root chord |
| `tail_arm` | 0.4 | Tail arm divided by wing span |

## Requirements

Each requirement has these fields:

| Field | Meaning |
|---|---|
| `name` | A name from the table below |
| `kind` | `"demand"` of the mission, `"balance"` for a law of physics, or `"limit"` of a part or a rule |
| `excess` | How far the aircraft misses the requirement. Zero or less meets it |
| `measure` | Unit of `excess`: `"share"` of the limit, `"metres"`, or mean `"chords"` of the wing |
| `is_tight` | Whether there is no room left |

These are the names:

| Requirement | What must hold |
|---|---|
| `stall speed` | The aircraft can fly at the stall speed of the mission at takeoff mass |
| `arrival in time` | The cruise airspeed covers the distance within the time limit, against the wind |
| `climb rate` | The thrust is enough to climb at the climb rate at cruise speed |
| `battery energy` | The battery holds the energy of the flight and the reserve |
| `takeoff mass limit`, `wing span limit` | The aircraft stays within the limits of the mission, if it has them |
| `battery behind the nose` | The battery fits behind the front of the body, with space for the nose |
| `battery in front of the payload` | The battery and the payload do not overlap |
| `body length` | The body is long enough for the payload, the avionics, and the tail cone |
| `tail behind the body` | The tail is behind the end of the body |
| `static margin` | The aircraft is stable by at least the static margin in the rules |
| `tail size` | The tail volume is at least that in the rules |
| `tail lift at the stall`, `tail download at the stall` | The tail can hold the aircraft in trim at the stall |
| `boom stiffness` | The boom bends no more than the rules allow |
| `propeller around the body` | The propeller on the nose is large enough next to the body |
| `propeller tip speed` | The tips are no faster than the rules allow, in cruise and in the climb |
| `motor voltage`, `motor current`, `battery current` | The motor and the battery stay within their limits, in cruise and in the climb |
| `climb before arrival` | The aircraft reaches the top of the climb before it arrives |
| `headwind` | The airspeed is higher than the headwind |
| `cruise above the stall` | The cruise airspeed is at least the stall margin in the rules times the stall speed |
| `takeoff mass adds up` | The lift carries the sum of the parts |
| `thrust in cruise` | The thrust equals the drag |

The battery moves along the body to balance the aircraft, so the two requirements for its position often control the design.
