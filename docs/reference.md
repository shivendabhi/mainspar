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

The distance must be at least as long as the climb covers at the stall speed.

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
| `concepts` | | One or more | | The concepts to compare |
| `style` | | | | A `Style` |
| `avionics` | | | | An `Avionics` |
| `battery_voltage` | V | Above 0 | | Voltage of the full battery with no current |
| `rules` | | | `Rules()` | The design rules in the next section |
| `starts` | | 1 to 1000 | 16 | Number of points from which the optimizer starts. More starts take longer, and are less likely to miss the lightest aircraft |

In Rust, `sizing::Brief` holds these inputs, and `starts` is an argument of `study::compare` and `sizing::size`. The brief also has `properties` and `updates`. The [guide](guide.md#use-mainspar-from-rust) shows how to use them.

## Rules

The rules are the margins of the design. You can leave out any of them. The defaults are assumptions for small aircraft.

| Input | Unit | Default | Meaning |
|---|---|---|---|
| `static_margin` | | 0.05 | Lowest distance from the centre of gravity to the neutral point, divided by the mean chord of the wing |
| `manoeuvre_factor` | | 3.8 | Lift in a manoeuvre, divided by weight. The default is that of the former FAR 23 normal category |
| `gust_speed` | m/s | 9 | Speed of a sharp vertical gust |
| `safety_factor` | | 1.5 | Ultimate load divided by limit load |
| `landing_factor` | | 4 | Load that a hard landing puts on the tail, divided by the weight of the tail |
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

`Study.solve()` returns a `Result`. The Rust function `study::compare` returns the same comparison, but each of its contenders holds the whole aircraft in `aircraft` and its name in `entry`.

| Field | Meaning |
|---|---|
| `winner` | Name of the lightest concept. It is `None` when other concepts tie with it, when no concept flies the mission, or when a concept that failed may fly it after all |
| `ranked` | A `Contender` for each concept that flies the mission, from the lightest to the heaviest |
| `failed` | A `Failure` for each concept that does not fly the mission |

### Contender

| Field | Unit | Meaning |
|---|---|---|
| `name` | | Name of the concept |
| `mass` | kg | Takeoff mass, as an `Estimate` |
| `behind` | kg | Takeoff mass above that of the lightest concept, as an `Estimate` |
| `ties` | | Whether the concept ties for the lowest mass |
| `wing_span` | m | Wing span |
| `wing_area` | m² | Wing area |
| `airspeed` | m/s | Airspeed in cruise |
| `masses` | kg | Mass of each part, by name. The masses add up to the takeoff mass |
| `controlling` | | Names of the requirements with no room left |
| `costs` | kg | Change of takeoff mass for one more unit of each number of the mission and the rules, by [name](#costs). It is `None` when the mass does not change smoothly |

An `Estimate` has a best estimate `value`, and the ends `low` and `high` of its 90% range. `high` is infinite when the concept may not be able to fly the mission.

### Costs

`costs` holds the change of takeoff mass, in kilograms, for one more unit of each of these numbers. The design adapts to the change. A number that costs nothing is left out. The altitude, the temperature, and the size of the payload are not in the list.

| Name in `costs` | Unit | Input |
|---|---|---|
| `payload mass` | kg | `payload_mass` |
| `distance` | m | `distance` |
| `time limit` | s | `time_limit` |
| `headwind` | m/s | `headwind` |
| `stall speed` | m/s | `stall_speed` |
| `climb rate` | m/s | `climb_rate` |
| `climb height` | m | `climb_height` |
| `battery reserve` |  | `battery_reserve` |
| `static margin` | chord | `static_margin` |
| `manoeuvre load` | g | `manoeuvre_factor` |
| `gust speed` | m/s | `gust_speed` |
| `safety factor` |  | `safety_factor` |
| `landing load` | g | `landing_factor` |
| `speed margin` |  | `speed_margin` |
| `tail volume` |  | `tail_volume` |
| `fin volume` |  | `fin_volume` |
| `boom slope` | rad | `boom_slope` |
| `greatest tail lift` |  | `tail_max_lift` |
| `propeller over body width` |  | `propeller_to_body` |
| `tail cone length` | body widths | `tail_cone` |
| `propeller tip speed` | m/s | `tip_speed` |

### Failure

| Field | Meaning |
|---|---|
| `name` | Name of the concept |
| `limiting` | The requirements in the way, and the share by which the closest aircraft misses each of them. It is empty when the search found no aircraft at all |
| `flies_with` | The uncertain inputs that let the concept fly, each alone at one end of its range |

## Requirements

`controlling` names these requirements:

| Requirement | What must hold |
|---|---|
| `stall speed` | The aircraft can fly at the stall speed of the mission at takeoff mass |
| `arrival in time` | The cruise airspeed covers the distance within the time limit, against the wind |
| `climb rate` | The thrust is enough to climb at the climb rate at cruise speed |
| `battery energy` | The battery holds the energy of the flight and the reserve |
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

The battery moves along the body to balance the aircraft, so the two requirements for its position often control the design.
