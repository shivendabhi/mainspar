# Reference

This page lists every input and result of the Python package. All quantities are in SI units, and angles are in radians. In a table of inputs, an empty default means that you must give a value.

**Inputs:** [Study](#study), [Mission](#mission), [Concept](#concept), [Style](#style), [Airfoil](#airfoil), [Avionics](#avionics), [Rules](#rules), [Score](#score)

**Results:** [Result](#result), [AirfoilResult](#airfoilresult), [CustomAirfoil](#customairfoil), [Aircraft](#aircraft), [Built](#built), [Requirement](#requirement), [Steps](#steps), [Sensitivity](#sensitivity)

The Rust types are close to these. To see their fields, run `cargo doc --open` in the repository.

## Study

A study is a mission, and how to size an aircraft for it.

| Input | Unit | Allowed values | Default | Meaning |
|---|---|---|---|---|
| `mission` | | [`Mission`](#mission) | | The flight |
| `concepts` | | [`Concept`](#concept) list | `()` | What `solve` compares |
| `style` | | [`Style`](#style) | | How the aircraft is built |
| `airfoil` | | [`Airfoil`](#airfoil) | `None` | Airfoil of the wing. With `None`, sizing chooses the camber and the thickness of a NACA four-digit airfoil |
| `avionics` | | [`Avionics`](#avionics) | | Equipment that mainspar does not estimate |
| `battery_voltage` | V | Above 0 | | Voltage of the full battery with no current |
| `rules` | | [`Rules`](#rules) | `Rules()` | Design margins |
| `score` | | [`Score`](#score) | `None` | What to look for. `None` is the least takeoff mass |
| `fixed` | | Within the range of the models | `{}` | [Unknowns](#unknowns) to hold, by name |
| `corrections` | | | `()` | Better numbers. `corrected` and `refine` fill this in |
| `starts` | | 1 to 1000 | 16 | Points from which the optimizer starts. More take longer, and are less likely to miss the best aircraft |

### Methods

| Method | Returns |
|---|---|
| `solve()` | A [`Result`](#result) that compares every concept |
| `size(concept)` | The best [`Aircraft`](#aircraft), or a [`NoAircraft`](#noaircraft) |
| `airfoils(concept, candidates)` | An [`AirfoilResult`](#airfoilresult) that compares a list of [`Airfoil`](#airfoil), and the NACA four-digit airfoil |
| `custom_airfoil(concept, rivals=())` | A [`CustomAirfoil`](#customairfoil), which changes the airfoil of the study a little |
| `evaluate(concept, design)` | The [`Aircraft`](#aircraft) with the dimensions `design` on this mission, whether or not it meets the requirements |
| `build(concept, aircraft)` | A [`Built`](#built), the aircraft again with real parts |
| `steps(concept, guesses=None)` | The [`Steps`](#steps) to an aircraft |
| `sensitivities(concept, aircraft)` | A list of [`Sensitivity`](#sensitivity), with the largest change for 1% first. `None` when the result does not change smoothly |
| `corrected(concept, design, numbers, source="")` | A new study, with the models corrected by `numbers` for `design` |
| `refine(concept, numbers, along=..., rounds=6, source="")` | The aircraft of each round, and the corrected study |

`design` is an `Aircraft`, or a dictionary with a value for each of its [unknowns](#unknowns). The guide lists [what you can correct](guide.md#use-better-numbers). By default, `refine` looks at neighbours along `wing_span`, `wing_chord`, `wing_thickness`, and `airspeed`.

`numbers` in `corrected` is a dictionary. In `refine` it is a function of a study and a list of aircraft. It returns one dictionary for each aircraft, and an empty one leaves the aircraft out.

The function `sweep(studies, concept)` sizes one aircraft for each study, and returns them in a list.

Every method raises a `ValueError` when an input is not valid. It raises a `RuntimeError` for a design that the models do not cover, such as a wing that is far too thick. `refine` also raises one when the aircraft still changes after the last round.

### Checks

The module `mainspar.checks` has functions that give better numbers. The guide shows how to [run the programs](guide.md#check-with-a-slower-program) and how to [fly the glides](guide.md#measure-the-drag-in-a-glide).

| Function | Returns |
|---|---|
| `calculix(study, aircraft)` | The stiffness and the strength of each wing in a list of aircraft. Pass it to `refine` |
| `su2(study, aircraft)` | The drag of each body in a list of aircraft. Pass it to `refine` |
| `buckling(study, aircraft)` | The lift at which the wing of one aircraft buckles, divided by its ultimate lift |
| `glide_drag(takeoff_mass, glides)` | An [`Estimate`](#estimate) of the drag in newtons, from at least four `Glide(height_lost, seconds, airspeed)` |

The first three raise a `RuntimeError` when their program is missing or stops.

In Rust, `sizing::Brief` holds these inputs, and `starts` is an argument of the functions that search. The brief also holds the [`properties`](guide.md#change-a-material) of the materials.

## Mission

A mission is a flight in one direction at a constant airspeed, with a climb at the start.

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

In Rust, `Mission` has no defaults, and its field `payload` holds the `mass` and the `size`.

## Concept

A concept is one kind of aircraft to size.

| Input | Values | Default | Meaning |
|---|---|---|---|
| `name` | Text | | Name in the results. Each concept needs its own |
| `flaps` | `True`, `False` | | Whether the wing has plain flaps that the aircraft lowers to fly slowly |
| `motors` | `1`, `2` | | One motor in the nose, or two on the wing |
| `tail` | `"conventional"`, `"vee"` | `"conventional"` | A horizontal tail with a fin, or a V tail |

In Rust, `study::Entry` holds the name, and `design::Concept` holds `lift`, `motors`, and `tail`.

## Style

The style is how you build. Every concept of a study has the same style.

| Input | Value | Construction |
|---|---|---|
| `wing` | `"wood-ribs"` | Wood spar and wood ribs under film |
| | `"carbon-spar-ribs"` | Carbon spar, a sandwich box at the nose of the wing, and wood ribs under film |
| | `"shell"` | Composite skin that carries load, over a foam core |
| `tail` | `"film"` | Open wood frame under film |
| | `"shell"` | Composite skin over a foam core |
| `body` | `"wood-frame"` | Wood truss under film, with plywood where loads enter |
| | `"shell"` | Moulded composite shell with plywood frames |
| `landing_gear` | `True`, `False` | Whether the aircraft has a landing gear, with two main wheels and a small tail wheel. It adds drag, and its mass is a share of the takeoff mass |

## Airfoil

An airfoil is a name and an outline. `Airfoil.read(path)` reads both from a coordinate file, and `write(path)` writes one. The file does not hold `lift_limit`.

| Input | Meaning |
|---|---|
| `name` | Name in the results |
| `outline` | At least 20 points `(x, y)` around the airfoil from the trailing edge, in either direction. The chord line may lie at an angle, and have any length |
| `lift_limit` | Another `Airfoil`, or `None`. The greatest lift of the wing is never more than with that one. `custom_airfoil` sets it to the airfoil that it started from |

An `Airfoil` also has its `camber` and its `thickness`, both divided by chord. For the wing, the camber can be from 0.02 to 0.05, and the thickness from 0.09 to 0.18. You cannot use an airfoil together with `wing_camber` or `wing_thickness` in `Study.fixed`.

An outline that is open, crosses itself, or is not smooth raises a `ValueError`. A file may list the points around the airfoil, or the number of points on each side and then each side from the front.

In Rust, `aero::Airfoil` has the functions `from_dat`, `from_outline`, and `with_lift_limit`.

## Avionics

| Input | Unit | Meaning |
|---|---|---|
| `mass` | kg | Mass of the autopilot, radio, servos, and wiring |
| `power` | W | Power that the avionics draw for the whole flight |
| `flap_mass` | kg | Mass of the extra servos and hinges for flaps. Concepts without flaps do not use it |

All three are required, and can be 0.

## Rules

The rules are the margins of the design. The defaults are assumptions for small aircraft.

| Input | Unit | Default | Meaning |
|---|---|---|---|
| `static_margin` | | 0.05 | Lowest distance from the centre of gravity to the neutral point, divided by the mean chord of the wing |
| `manoeuvre_factor` | | 3.8 | Lift in a manoeuvre, divided by weight. The default is that of the former FAR 23 normal category |
| `gust_speed` | m/s | 9 | Speed of a sharp vertical gust |
| `safety_factor` | | 1.5 | Ultimate load divided by limit load |
| `landing_factor` | | 4 | Load of a hard landing on the tail and on the mount of the landing gear, divided by the weight that they carry |
| `stall_margin` | | 1.3 | Lowest cruise airspeed, divided by the stall speed of the mission |
| `speed_margin` | | 1.25 | Highest airspeed that the structure is built for, divided by the cruise airspeed |
| `wing_twist` | rad | 0.035 | Largest angle that the air turns the wing tips through in level flight at the highest airspeed |
| `twist_off_margin` | | 1.2 | Lowest airspeed at which the wing may twist off, divided by the highest airspeed |
| `tail_volume` | | 0.5 | Area of the horizontal tail times tail arm, divided by wing area times mean chord |
| `fin_volume` | | 0.04 | Area of the fin times tail arm, divided by wing area times wing span |
| `boom_slope` | rad | 0.02 | Largest angle that the tail boom bends through under load |
| `tail_max_lift` | | 0.8 | Largest lift coefficient of the tail, up or down |
| `propeller_to_body` | | 2 | Lowest diameter of a propeller on the nose, divided by the mean of the width and height of the body |
| `tail_cone` | | 2 | Lowest length of the body behind the payload, divided by its width or height, whichever is larger. The avionics and the front of the boom need at least 0.27 m |
| `tip_speed` | m/s | 170 | Highest speed of the propeller tips |

The tail arm is the distance from the quarter chord of the wing to that of the tail. For a V tail, both volumes are those of the horizontal tail and the fin that it replaces, and the fin volume must be at least 0.004 times the tail volume.

## Score

A score rates an aircraft by a formula of yours. More is better.

| Input | Unit | Default | Meaning |
|---|---|---|---|
| `formula` | | | Function of a [`Flown`](#flown). It must give a number above zero and change smoothly |
| `payload_mass` | kg | `None` | Lowest and highest payload mass to try. `None` keeps that of the mission |
| `distance` | m | `None` | Lowest and highest distance to try. `None` keeps that of the mission |

## Result

`Study.solve` returns a `Result`.

| Field | Meaning |
|---|---|
| `winner` | Name of the best concept, or `None` when there is no clear one |
| `ranked` | A [`Contender`](#contender) for each concept that flies the mission, from the best to the worst |
| `failed` | A [`Failure`](#failure) for each concept that does not |

`winner` is `None` when other concepts tie with the best one, when no concept flies the mission, or when a concept in `failed` may fly it after all.

In Rust, the type is `study::Study`.

### Contender

| Field | Meaning |
|---|---|
| `name` | Name of the concept |
| `aircraft` | Its best [`Aircraft`](#aircraft) |
| `merit` | Takeoff mass in kg, or the score, as an [`Estimate`](#estimate) |
| `behind` | How much worse `merit` is than that of the best concept, as an [`Estimate`](#estimate) |
| `ties` | Whether the concept ties for the first place |
| `drivers` | A list of `Driver`, which are the uncertain inputs that move `behind`. The largest change comes first |
| `sensitivities` | A list of [`Sensitivity`](#sensitivity), or `None` |

A `Driver` has the name of the `input`, and the change of `behind` with that input `at_low` and `at_high`, the two ends of its range.

### Estimate

| Field | Meaning |
|---|---|
| `value` | Best estimate |
| `low`, `high` | Ends of the 90% range |

When the concept may not be able to fly the mission, `high` is infinite for a takeoff mass, or `low` is zero for a score.

### Failure

| Field | Meaning |
|---|---|
| `name` | Name of the concept |
| `limiting` | Each [`Requirement`](#requirement) that the closest aircraft misses. Empty when the search found no aircraft at all |
| `flies_with` | The uncertain inputs that let the concept fly, each alone at one end of its range |

## AirfoilResult

`Study.airfoils` returns an `AirfoilResult`.

| Field | Meaning |
|---|---|
| `ranked` | A [`RankedAirfoil`](#rankedairfoil) for each airfoil that gives an aircraft, from the best to the worst. `NACA four-digit` stands for the airfoil that sizing takes when a study has none |
| `not_judged` | Dictionary of the airfoils that the models do not cover or are not sure about, with the reason. They may be better or worse than the others |
| `failed` | Dictionary of the airfoils without an aircraft that flies the mission, with each [`Requirement`](#requirement) that the closest one misses |

In Rust, the type is `study::AirfoilStudy`.

### RankedAirfoil

| Field | Meaning |
|---|---|
| `name` | Name of the airfoil |
| `aircraft` | The best [`Aircraft`](#aircraft) with it |
| `merit` | Takeoff mass in kg, or the score |
| `behind` | How much worse `merit` is than that of the best airfoil |
| `points` | A `WingPoint` for `cruise and climb`, `stall`, and `highest airspeed`. Each has a `name`, and the mean `lift_coefficient` and `reynolds` number of the wing |
| `ties` | Whether the airfoil may be as good as the best. It is then behind by less than 10% of airfoil drag and 10% of greatest lift are worth together |
| `merit_at_low_reynolds` | For an airfoil that ties, `merit` when the wing and tail act as they do at 70% of their Reynolds number |
| `merit_when_rough` | For an airfoil that ties, `merit` when the flow over the wing and tail is turbulent from 5% of the chord, as on a rough or dirty surface |

The last two are `None` for an airfoil that does not tie, and when no aircraft flies the mission under that condition. Below a Reynolds number of 100,000 in cruise, the order of the airfoils means nothing.

## CustomAirfoil

`Study.custom_airfoil` returns a `CustomAirfoil`.

| Field | Meaning |
|---|---|
| `airfoil` | The new [`Airfoil`](#airfoil), with the start as its `lift_limit` |
| `aircraft` | The [`Aircraft`](#aircraft) with it |
| `merit` | Takeoff mass in kilograms, or the score |
| `start_merit` | `merit` with the airfoil of the study |
| `merit_with_predicted_lift` | `merit` with all the greatest lift that the airfoil network predicts for the new shape. `None` when the network is not sure |
| `against` | List of the reasons to keep the airfoil of the study. Empty when the new shape is worth it |

Drag is a mean over several flight conditions here, so `merit` differs a little from that of `Study.airfoils`. The function raises a `ValueError` when the study has no airfoil, when no aircraft with it flies the mission, or when the models are not sure about it.

In Rust, the function is `study::custom_airfoil`.

## Aircraft

| Field | Meaning |
|---|---|
| `takeoff_mass` | In kg |
| `masses` | Dictionary with the mass of each part in kg. They add up to the takeoff mass |
| `parts` | List of `Part`, with more about the same parts |
| `unknowns` | Dictionary of the [numbers that sizing found](#unknowns) |
| `flown` | What the aircraft does on the mission, as a [`Flown`](#flown) |
| `design` | Dimensions of the wing, tail, body, boom, landing gear, motor, propeller, and battery, such as `design.wing.surface.span` |
| `performance` | Lift, each source of drag, static margin, stall, and the power system in cruise and in the climb, such as `performance.drag.induced` |
| `cruise` | Air, airspeed, and angles in cruise |
| `wing_flex` | How the wing bends and twists, as a [`WingFlex`](#wingflex) |
| `requirements` | Every [`Requirement`](#requirement) |
| `controlling` | Names of the requirements with no room left, without the laws of physics |
| `at_model_limit` | Names of the unknowns that stopped at the edge of what the models cover |

A `Part` has a `name`, a `mass`, a `position` in metres from the nose (aft, right, and up), and a `source`. The source is `None` for a mass that the models calculated.

`design`, `performance`, and `cruise` have the fields of the Rust types `Design`, `Performance`, and `Flight`. `cargo doc --open` shows each field with its unit.

### Flown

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

### WingFlex

| Field | Unit | Meaning |
|---|---|---|
| `spar` | | Sections of the spar from the root to the tip. Each has its `fraction` of the way to the tip, its `depth`, the `cap_area` of one cap, and its `web_thickness`. `skin_strain` and `web_stress` are the most that the skin takes in compression and the web in shear. `strength` is the lift at which the first part fails there by the formulas, divided by the ultimate lift. Where a skin helps to carry the bending, it counts the extra length that the caps run towards the tip |
| `ultimate_lift` | N | Lift that the whole wing must carry without breaking |
| `ratios` | | What better numbers make of the `bending` stiffness, the `twist` stiffness, and the `strength` of the wing. 1 without a correction |
| `torsion_stiffness` | N m² | Stiffness against twist at the root. It changes with the cube of the chord |
| `tip_rise` | m | How far the wing tips rise in cruise |
| `tip_twist` | rad | How far the air turns the tips in cruise, nose up |
| `fastest_tip_twist` | rad | How far the air turns the tips in level flight at the highest airspeed, nose up |
| `twist_off_airspeed` | m/s | Airspeed at which the wing twists off |
| `build_washout` | rad | Angle by which the tips point down from the root as you build the wing |

`design` describes the wing in cruise. To get that shape in flight, build the wing with `build_washout`, and with its tips lower by `tip_rise`.

### Unknowns

Sizing finds these numbers, and every other dimension follows from them. You can put any of them in `Study.fixed`, except the last two.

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
| `wing_skin` | m | Thickness of the wing skin, all layers together. The skin is the shell, both faces of the sandwich box, or the balsa sheeting, by `Style.wing`. Balsa sheeting carries no bending, so it gets thicker only when the wing needs more stiffness against twist |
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
| `payload_clearance` | m | Least space between the payload and the outside of the body on each side, at least 10 mm. It grows when thick longerons need more room. The body can be larger around a wide motor or a thick boom, and a shell is an oval around the corners of this space |
| `payload_mass`, `distance` | kg, m | Those of the mission, unless a score opens a range |

### NoAircraft

You get a `NoAircraft` when no aircraft of the concept flies the mission. Its field `limiting` lists each [`Requirement`](#requirement) that the closest aircraft misses. The list is empty when the search found no aircraft at all.

## Built

`Study.build` returns a `Built`, the aircraft with real parts.

| Field | Meaning |
|---|---|
| `aircraft` | The [`Aircraft`](#aircraft), whose takeoff mass counts the parts, to within 0.1% |
| `wing` | A `SurfaceParts` |
| `tail` | A list of `SurfaceParts`, with the horizontal tail and then the fin, or with the V tail |
| `body` | A `BodyParts` with the body, the boom, and the landing gear |

`Built`, `SurfaceParts`, and `BodyParts` all have these three:

| Name | Meaning |
|---|---|
| `parts` | A list of `BuiltPart`, one for each solid |
| `masses` | Dictionary with the mass in kg of each line of `Aircraft.masses` that has parts |
| `write(path)` | Writes the solids to a STEP file in millimetres |

A `BuiltPart` has a `name`, the `line` of the mass list that it belongs to, a `mass`, a `volume` in cubic metres, and its `centre` of gravity in metres from the nose (aft, right, and up). No two parts of an aircraft have the same name.

A `SurfaceParts` also has these fields:

| Field | Meaning |
|---|---|
| `caps` | The width and the height of a spar cap at five values of `distance` from the root, all in metres. The edges are straight from one to the next |
| `web_thicknesses` | Thickness of the web between each two of these places in metres, laminate and core together |
| `ribs` | Number of ribs. A wing has one in the middle |
| `rib_spacing` | From the middle of one rib to the middle of the next, in metres. `None` for a surface without ribs |

A `BodyParts` also has `equipment`, a list of `BuiltPart` with the battery, the payload, the avionics, and the motors as plain boxes and cylinders. `write` includes them, and `parts` and `masses` leave them out.

The skin has a whole number of layers. A layer is 0.12 mm in a shell and 0.12 mm on each face of a nose box, and balsa comes in steps of 0.8 mm. `build` tries the skins from stock on both sides of the one that sizing chose, and keeps the better aircraft. To choose the skin yourself, set `wing_skin` in `Study.fixed`. The wall of the boom is one stock tube, with layers of 0.12 mm on top where the loads need them.

Glue, joints, coverings, edges, hinges, diagonals of the tail, servos, propellers, motor pods, and speed controllers have a mass in `Aircraft.masses`, but no parts.

`build` raises a `ValueError` in these cases:

- A part does not fit, or two parts would share space. The message names them.
- No aircraft with a skin from stock flies the mission.
- The study is corrected with a better mass for a line that has parts, other than the landing gear. The parts bring their own masses.

In Rust, the function is `parts::build`, and the types are `Built`, `SurfaceParts`, `BodyParts`, and `Part`. Their method `step` returns the text of the file.

## Requirement

| Field | Meaning |
|---|---|
| `name` | One of the names below |
| `kind` | `"demand"` of the mission, `"balance"` for a law of physics, or `"limit"` of a part or a rule |
| `excess` | How far the aircraft misses the requirement. Zero or less meets it |
| `measure` | Unit of `excess`, which is a `"share"` of the limit, `"metres"`, or mean `"chords"` of the wing |
| `is_tight` | Whether there is no room left |

| Name | What must hold |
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
| `tail behind the wing` | The tail is behind the rear edge of the wing |
| `tail span` | The tail is no wider than the wing |
| `longerons in the body` | The longerons of a wood frame fit beside the payload and into both ends of the body |
| `static margin` | The aircraft is stable by at least the static margin in the rules |
| `tail size` | The tail volume is at least that in the rules |
| `tail lift at the stall`, `tail download at the stall` | The tail can hold the aircraft in trim at the stall |
| `boom stiffness` | The boom bends no more than the rules allow |
| `wing twist` | The air turns the wing tips no further than the rules allow at the highest airspeed |
| `twist-off speed` | The wing twists off only above the highest airspeed times the margin in the rules |
| `propeller around the body` | The propeller on the nose is large enough next to the body |
| `propeller tip speed` | The tips are no faster than the rules allow, in cruise and in the climb |
| `motor voltage`, `motor current`, `battery current` | The motor and the battery stay within their limits, in cruise and in the climb |
| `climb before arrival` | The aircraft reaches the top of the climb before it arrives |
| `headwind` | The airspeed is higher than the headwind |
| `cruise above the stall` | The cruise airspeed is at least the stall margin in the rules times the stall speed |
| `takeoff mass adds up` | The lift carries the sum of the parts |
| `thrust in cruise` | The thrust equals the drag |

`motor voltage`, `motor current`, `battery current`, and `propeller tip speed` each appear twice, and end in `in cruise` or `in the climb`.

The battery moves along the body to balance the aircraft. For this reason, `battery behind the nose` and `battery in front of the payload` often control a design.

## Steps

`Study.steps` returns `Steps`.

| Field | Meaning |
|---|---|
| `closure` | A `Sketch` from the range equation, with nothing but guesses |
| `airspeeds` | A `Sketch` with a drag estimate for each airspeed that was tried |
| `first` | The first whole aircraft. It is `None` when no sketch closes, and a [`NoAircraft`](#noaircraft) when its shape cannot fly the mission |
| `decisions` | Each `Decision`, in order. Empty when there is no first aircraft |
| `last` | The aircraft that the steps arrive at |
| `together` | The aircraft from solving everything together |
| `gap` | How much heavier `last` is than `together`, as a share. With a score, how much higher the score of `together` is |

| Type | Fields |
|---|---|
| `Sketch` | `airspeed`, `lift_to_drag`, `battery_share` of the takeoff mass, and `takeoff_mass`, which is `None` when the mission does not close |
| `Decision` | `name` of the dimension, its `trials`, the index `chosen` of the best trial, and the best `aircraft` |
| `Trial` | The `value` that was tried, and the `aircraft` sized around it, or `None` |

### Guesses

The steps start from these assumptions. Pass a dictionary as `guesses` to replace some of them.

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

## Sensitivity

| Field | Meaning |
|---|---|
| `name` | A number from the table below, or an uncertain input of the models, such as `battery.energy_per_mass` |
| `unit` | Unit of the number. It is empty for a ratio |
| `value` | Value of the number in the study |
| `per_unit` | Change of the takeoff mass or the score for one more unit |
| `per_percent` | Change when the number is 1% larger |

The changes hold when the design adapts. An input that changes nothing is left out. So are the altitude, the temperature, and the size of the payload.

The inputs of the study have these names:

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
| `wing twist` | `wing_twist` |
| `twist-off margin` | `twist_off_margin` |
| `tail volume` | `tail_volume` |
| `fin volume` | `fin_volume` |
| `boom slope` | `boom_slope` |
| `greatest tail lift` | `tail_max_lift` |
| `propeller over body width` | `propeller_to_body` |
| `tail cone length` | `tail_cone` |
| `propeller tip speed` | `tip_speed` |
