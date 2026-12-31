//! Checks of the whole sizing. Run them with `cargo test --release`.

use nalgebra::{SMatrix, SVector};

use super::search::MAX_EVALUATIONS;
use super::unknowns::NAMES;
use super::*;
use crate::aero::{Airfoil, Grid};
use crate::design::{Lift, Motors, TailShape};
use crate::fixtures::{brief, models, outline, two_parabolas};
use crate::goal::{Goal, Score};
use crate::mission::{Mission, Payload};
use crate::optimize::{Values, minimize};
use crate::parallel::in_parallel;
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};

fn lightest(brief: &Brief, starts: usize) -> Aircraft {
    match size(brief, Concept::default(), &models(), starts).unwrap() {
        Outcome::Solved(aircraft) => *aircraft,
        Outcome::DoesNotClose { limiting } => panic!("no aircraft, because of {limiting:?}"),
    }
}

/// The two projections of a V tail do the work of a horizontal tail and a fin.
#[test]
fn a_v_tail_has_the_area_of_both_tails() {
    let (models, brief) = (models(), brief());
    let design = |tail| {
        let concept = Concept {
            tail,
            ..Concept::default()
        };
        let problem = Problem::new(&brief, concept, &models).unwrap();
        let point = &problem.starting_points(1).unwrap()[0];
        problem.aircraft(point).unwrap().design
    };
    let both = design(TailShape::Conventional).tail;
    let vee = design(TailShape::Vee).tail;
    let near = |actual: f64, expected: f64| assert!((actual / expected - 1.0).abs() < 1e-9);
    let area = vee.surface.area();
    assert_eq!(vee.fin, None);
    near(area * vee.dihedral.cos().powi(2), both.surface.area());
    near(area * vee.dihedral.sin().powi(2), both.fin.unwrap().area());
}

/// Panels that cross a wake line of the wing get a false force, which depends on where the
/// grid puts the line.
#[test]
fn the_induced_drag_of_a_v_tail_does_not_depend_on_the_grid() {
    let (models, brief) = (models(), brief());
    let concept = Concept {
        tail: TailShape::Vee,
        ..Concept::default()
    };
    let shifted = Aerodynamics::new(Grid {
        wing: [4, 9],
        ..Grid::COARSE
    })
    .unwrap();
    let problem = Problem::new(&brief, concept, &models).unwrap();
    for point in problem.starting_points(200).unwrap() {
        let aircraft = problem.aircraft(&point).unwrap();
        let [drag, other] = [&models.aerodynamics, &shifted].map(|model| {
            let forces = model.forces(&aircraft.design, concept, &aircraft.cruise);
            forces.unwrap().drag.induced
        });
        assert!((drag / other - 1.0).abs() < 0.05, "{drag} N and {other} N");
    }
}

/// A level tail that turns can come close to a wake line at its rear edge.
#[test]
fn the_induced_drag_of_a_low_tail_does_not_depend_on_the_grid() {
    let (models, brief) = (models(), brief());
    let concept = Concept::default();
    let fine = Aerodynamics::new(Grid::FINE).unwrap();
    let problem = Problem::new(&brief, concept, &models).unwrap();
    let mut aircraft = problem
        .aircraft(&problem.starting_points(1).unwrap()[0])
        .unwrap();
    aircraft.cruise.tail_angle = -0.1;
    let mut design = aircraft.design.clone();
    let mut worst = 0.0_f64;
    for (step, height) in (0..60).flat_map(|step| [(step, 0.01), (step, 0.03)]) {
        design.tail.surface.span = design.wing.surface.span * (0.2 + 0.01 * f64::from(step));
        design.tail.height = -height;
        let [coarse, fine] = [&models.aerodynamics, &fine].map(|model| {
            let forces = model.forces(&design, concept, &aircraft.cruise);
            forces.unwrap().drag.induced
        });
        worst = worst.max((coarse / fine - 1.0).abs());
    }
    println!("{worst:.4}");
    assert!(worst < 0.1, "the grids differ by {worst}");
}

/// A higher stall speed only makes the mission easier.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_v_tail_flies_an_easier_mission() {
    let concept = Concept {
        tail: TailShape::Vee,
        ..Concept::default()
    };
    let mut last = f64::INFINITY;
    for stall_speed in [12.0, 12.5, 13.0] {
        let mut brief = brief();
        brief.mission.stall_speed = stall_speed;
        let Outcome::Solved(aircraft) = size(&brief, concept, &models(), 8).unwrap() else {
            panic!("no aircraft at {stall_speed} m/s");
        };
        let mass = aircraft.masses.total();
        println!("{stall_speed} m/s, {mass:.3} kg");
        assert!(mass < last);
        last = mass;
    }
}

/// Works out each demand and the balance of one aircraft from the forces and powers that
/// the models give. The aircraft need not meet any requirement.
#[test]
fn demands_and_balance_match_a_hand_calculation() {
    let (models, brief) = (models(), brief());
    for motors in [Motors::One, Motors::Two] {
        let concept = Concept {
            motors,
            ..Concept::default()
        };
        let problem = Problem::new(&brief, concept, &models).unwrap();
        let point = &problem.starting_points(1).unwrap()[0];
        let aircraft = problem.aircraft(point).unwrap();
        let (design, air) = (&aircraft.design, brief.mission.air());
        let airspeed = aircraft.cruise.airspeed;
        let excess = |name: &str| {
            let mut requirements = aircraft.requirements.iter();
            requirements.find(|r| r.name == name).expect(name).excess
        };
        let near = |name: &str, expected: f64| {
            let actual = excess(name);
            assert!(
                (actual - expected).abs() < 1e-9,
                "{name}: {actual} is not {expected}"
            );
        };

        let forces = models
            .aerodynamics
            .forces(design, concept, &aircraft.cruise)
            .unwrap();
        let weight = forces.lift;
        let mass = weight / 9.80665;
        let run = |shaft_speed| {
            let power = &models.power;
            power
                .operate(&design.power, motors, air, airspeed, shaft_speed)
                .unwrap()
        };
        let performance = &aircraft.performance;
        let cruise = run(performance.cruise_shaft_speed);
        let climb = run(performance.climb_shaft_speed);
        let drag = forces.drag.total();
        if motors == Motors::Two {
            // Two housings of 9 cm for a 1 kg motor, with a drag coefficient of 0.2.
            let diameter = 0.09 * design.power.motor.mass.cbrt();
            let area = 0.5 * std::f64::consts::PI * diameter.powi(2);
            let pods = 0.2 * area * 0.5 * air.density * airspeed.powi(2);
            assert!((forces.drag.pods / pods - 1.0).abs() < 1e-9);
        }
        near("thrust in cruise", 1.0 - cruise.thrust / drag);
        // Climbing at 2 m/s takes 2 W for each newton of weight.
        let needed = drag + 2.0 * weight / airspeed;
        near("climb rate", 1.0 - climb.thrust / needed);
        // 100 km in an hour is 27.78 m/s, and the wind adds 5 m/s.
        near("arrival in time", 1.0 - airspeed / (100.0 / 3.6 + 5.0));

        // The climb takes 60 s, and 10 W go to the avionics all the time.
        let flight = 100e3 / (airspeed - 5.0);
        let used =
            cruise.chemical_power * (flight - 60.0) + climb.chemical_power * 60.0 + 10.0 * flight;
        let stored = design.power.battery.mass * 250.0 * 3600.0;
        near("battery energy", used / (0.8 * stored) - 1.0);

        // The parts balance where the lift acts, so nothing turns the aircraft.
        let centre = aircraft.masses.centre_of_gravity().unwrap()[0];
        assert!(forces.moment_about(centre).abs() < 1e-9 * weight);
        near("takeoff mass adds up", aircraft.masses.total() / mass - 1.0);
        let place = |name: &str| {
            let mut parts = aircraft.masses.items.iter();
            parts.find(|item| item.name.0 == name).expect(name).position[0]
        };
        // Each surface has a quarter of its root chord in front of its place.
        let (wing, tail, body) = (&design.wing, &design.tail, &design.body);
        let chord = tail.surface.root_chord.max(tail.fin.unwrap().root_chord);
        let front = tail.arm - 0.25 * chord;
        near(
            "tail behind the wing",
            0.75 * wing.surface.root_chord - front,
        );
        near("tail behind the body", body.length - wing.x - front);
        near("tail span", tail.surface.span / wing.surface.span - 1.0);
        // Half of the 0.3 m payload, and half of the 0.12 m avionics.
        assert!((place("avionics") - place("payload") - 0.21).abs() < 1e-9);
    }
}

/// The body grows where the motor, the boom, or the longerons need more room than the payload.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_parts_fit_into_the_body() {
    let flat = [0.3, 0.15, 0.03];
    let missions = [
        (2.0, flat, 100e3, BodyStyle::WoodFrame),
        (2.0, flat, 150e3, BodyStyle::WoodFrame),
        (2.0, flat, 150e3, BodyStyle::Shell),
        // Thick longerons reach into the corners beside this payload.
        (8.5, [0.3, 0.12, 0.12], 100e3, BodyStyle::WoodFrame),
        // The avionics lie between these narrow payloads and the boom.
        (0.3, [0.12, 0.05, 0.05], 50e3, BodyStyle::WoodFrame),
        (0.3, [0.1, 0.03, 0.03], 50e3, BodyStyle::Shell),
    ];
    let mut cases = Vec::new();
    for mission in missions {
        for motors in [Motors::One, Motors::Two] {
            for tail in [TailShape::Conventional, TailShape::Vee] {
                cases.push((mission, motors, tail));
            }
        }
    }
    let models = models();
    in_parallel(&cases, |case| {
        let &((mass, size, distance, body), motors, tail) = case;
        let mut brief = brief();
        brief.mission.payload = Payload { mass, size };
        brief.mission.distance = distance;
        brief.mission.time_limit = distance / 100e3 * 3600.0;
        brief.style.body = body;
        let concept = Concept {
            motors,
            tail,
            ..Concept::default()
        };
        let Outcome::Solved(aircraft) = super::size(&brief, concept, &models, 2).unwrap() else {
            panic!("no aircraft for {case:?}");
        };
        if let Err(error) = crate::parts::build(&brief, concept, &models, &aircraft) {
            panic!("{case:?}: {error}");
        }
    });
}

/// This mission needs more energy than the aircraft can carry. The body is flat, so the tail sits
/// close to the wake of the wing. An aircraft flew the mission with a false thrust on its tail.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn no_aircraft_flies_on_a_false_thrust() {
    let mut far = brief();
    far.mission = Mission {
        payload: Payload {
            mass: 0.8,
            size: [0.2, 0.1, 0.04],
        },
        distance: 180e3,
        time_limit: 7200.0,
        headwind: 4.0,
        stall_speed: 9.0,
        climb_rate: 2.5,
        climb_height: 100.0,
        altitude: 500.0,
        temperature: 298.15,
        battery_reserve: 0.25,
        ..far.mission
    };
    far.style = Style {
        wing: WingStyle::CarbonSparRibs,
        tail: TailStyle::Film,
        body: BodyStyle::WoodFrame,
        landing_gear: true,
    };
    far.avionics = Avionics {
        mass: 0.25,
        power: 8.0,
        flap_mass: 0.05,
    };
    far.battery_voltage = 16.8;
    far.rules.static_margin = 0.08;
    far.rules.gust_speed = 7.5;
    if let Outcome::Solved(aircraft) = size(&far, Concept::default(), &models(), 16).unwrap() {
        let induced = aircraft.performance.drag.induced;
        panic!("{induced} N of induced drag");
    }
}

/// The nose tapers, so the motor has the least room at its front. The first payload is lower than
/// the motor.
#[test]
fn the_nose_holds_the_motor() {
    let (models, mut brief) = (models(), brief());
    for payload_height in [0.03, 0.06] {
        brief.mission.payload.size[2] = payload_height;
        let problem = Problem::new(&brief, Concept::default(), &models).unwrap();
        let mut unknowns = problem.unknowns(&problem.starting_points(1).unwrap()[0]);
        unknowns.motor_mass = 1.0;
        let [diameter, length] = super::motor_size(unknowns.motor_mass);
        let body = problem.design(&unknowns).body;
        let front = 0.5 - 0.5 * length / body.nose.length;
        let width = body.height * (body.nose.end + (1.0 - body.nose.end) * front);
        assert!((width - diameter - 0.02).abs() < 1e-9, "{width}");
        assert!(body.nose.end <= 1.0, "{}", body.nose.end);
    }
}

/// The rear end is 0.47 of the body, or as wide as the boom and its walls need.
#[test]
fn the_rear_end_of_the_body_holds_the_boom() {
    let (models, brief) = (models(), brief());
    let problem = Problem::new(&brief, Concept::default(), &models).unwrap();
    let mut unknowns = problem.unknowns(&problem.starting_points(1).unwrap()[0]);
    for (share, end) in [(0.2, 0.47), (0.35, 0.5), (0.7, 1.0)] {
        let body = problem.design(&unknowns).body;
        unknowns.boom_diameter = share * body.width.min(body.height);
        let body = problem.design(&unknowns).body;
        assert!((body.cone.end - end).abs() < 1e-9, "{}", body.cone.end);
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_answer_does_not_depend_on_the_start() {
    let (models, brief) = (models(), brief());
    let problem = Problem::new(&brief, Concept::default(), &models).unwrap();
    let starts = problem.starting_points(100).unwrap();
    let masses: Vec<f64> = in_parallel(&starts, |start| problem.solve(start))
        .into_iter()
        .flatten()
        .map(|found| found.values.objective.exp())
        .collect();
    let best = masses.iter().copied().fold(f64::INFINITY, f64::min);
    let agree = masses.iter().filter(|mass| **mass < best * 1.001).count();
    println!("{agree} of 100 starts agree on {best:.4} kg");
    assert!(agree >= 95);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_headwind_makes_the_whole_aircraft_heavier() {
    let calm = Brief {
        mission: Mission {
            headwind: 0.0,
            ..brief().mission
        },
        ..brief()
    };
    let plain = lightest(&brief(), 4);
    assert!(lightest(&calm, 4).masses.total() < 0.98 * plain.masses.total());
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn everything_fits_into_the_sized_aircraft() {
    let aircraft = lightest(&brief(), 4);
    let (body, wing) = (&aircraft.design.body, &aircraft.design.wing);
    // The corner of the 0.12 m square payload is inside the oval.
    let corner = (0.12 / body.width).powi(2) + (0.12 / body.height).powi(2);
    assert!(corner < 1.0, "{corner}");
    // Behind the 0.3 m payload, the body is twice as long as it is high.
    let cone = body.length - (wing.x + 0.15);
    assert!(cone > 2.0 * body.height - 1e-6, "{cone}");
    let propeller = aircraft.design.power.propeller.diameter;
    assert!(propeller > 2.0 * body.width - 1e-6, "{propeller}");
}

/// The search that explains a failure also finds the lightest aircraft, if there is one.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_late_success_is_still_the_lightest() {
    let (models, brief) = (models(), brief());
    let problem = Problem::new(&brief, Concept::default(), &models).unwrap();
    let points = problem.starting_points(4).unwrap();
    let Found::Best(late) = problem.explain(&points).unwrap() else {
        panic!("no aircraft");
    };
    let late = problem.aircraft(&late).unwrap();
    let ratio = late.masses.total() / lightest(&brief, 4).masses.total();
    println!("late success is {ratio:.4} times as heavy");
    assert!(ratio < 1.01);
}

/// A climb of 1000 s leaves at most 12 m/s over the ground for 12 km.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_long_climb_ends_before_arrival() {
    let brief = long_climb(12e3);
    let aircraft = lightest(&brief, 4);
    let ground_speed = aircraft.cruise.airspeed - 5.0;
    println!(
        "{:.2} kg at {ground_speed:.1} m/s over the ground",
        aircraft.masses.total()
    );
    assert!(ground_speed * 1000.0 < 12e3 * (1.0 + 1e-6));
}

/// At 15.6 m/s, 1.3 times the stall speed, a climb of 1000 s covers 10.6 km against the
/// wind.
#[test]
fn a_distance_too_short_for_the_climb_is_an_error() {
    let result = size(&long_climb(10e3), Concept::default(), &models(), 1);
    assert!(matches!(result, Err(SizingError::Brief(_))), "{result:?}");
}

fn long_climb(distance: f64) -> Brief {
    Brief {
        mission: Mission {
            distance,
            climb_height: 1000.0,
            climb_rate: 1.0,
            ..brief().mission
        },
        ..brief()
    }
}

/// An aircraft that arrives within an hour also arrives within ten.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn more_time_never_makes_the_aircraft_heavier() {
    let masses = [1.0, 3.0, 10.0].map(|hours| {
        let brief = Brief {
            mission: Mission {
                time_limit: hours * 3600.0,
                ..brief().mission
            },
            ..brief()
        };
        lightest(&brief, 4).masses.total()
    });
    println!("1, 3, and 10 hours: {masses:.3?} kg");
    assert!(masses[1] < masses[0]);
    assert!(masses[2] < masses[1] * 1.001);
}

#[test]
fn a_mission_without_a_climb_rate_is_an_error() {
    let brief = Brief {
        mission: Mission {
            climb_rate: 0.0,
            ..brief().mission
        },
        ..brief()
    };
    let result = size(&brief, Concept::default(), &models(), 1);
    assert!(matches!(result, Err(SizingError::Brief(_))), "{result:?}");
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn an_impossible_mission_names_the_demands_in_the_way() {
    let limiting = |hours: f64| {
        let far = Brief {
            mission: Mission {
                distance: 1200e3,
                time_limit: hours * 3600.0,
                ..brief().mission
            },
            ..brief()
        };
        let outcome = size(&far, Concept::default(), &models(), 4).unwrap();
        println!("{hours} hours: {outcome:?}");
        let Outcome::DoesNotClose { limiting } = outcome else {
            panic!("an aircraft flew 1200 km");
        };
        limiting
            .iter()
            .map(|demand| demand.name)
            .collect::<Vec<_>>()
    };
    // 48 hours leave time to fly at any speed, but 12 hours need 33 m/s.
    assert_eq!(limiting(48.0), ["battery energy"]);
    assert_eq!(limiting(12.0), ["arrival in time", "battery energy"]);
}

/// These unknowns follow from the requirements below, once the others are given.
const FOLLOWING: [&str; 7] = [
    "angle",
    "tail_angle",
    "cruise_shaft_speed",
    "climb_shaft_speed",
    "wing_chord",
    "wing_x",
    "battery_mass",
];
const HELD: [&str; 7] = [
    "takeoff mass adds up",
    "thrust in cruise",
    "climb rate",
    "battery energy",
    "stall speed",
    "battery behind the nose",
    "battery in front of the payload",
];

/// Place of an unknown in the array that the optimizer sees, when all are free.
fn place(name: &str) -> usize {
    NAMES.iter().position(|known| *known == name).unwrap()
}

/// Newton steps on the requirements, which `slsqp` has no part in.
fn close(problem: &Problem, mut x: Vec<f64>) -> Option<Values> {
    let columns = FOLLOWING.map(place);
    let requirements = problem.aircraft(&x).ok()?.requirements;
    let rows = HELD.map(|name| requirements.iter().position(|r| r.name == name).unwrap());
    for _ in 0..20 {
        let values = problem.values(&x)?;
        let excess = SVector::<f64, 7>::from_fn(|i, _| values.constraints[rows[i]]);
        if excess.amax() < 1e-9 {
            return Some(values);
        }
        let slopes =
            SMatrix::<f64, 7, 7>::from_fn(|i, j| values.constraint_gradients[rows[i]][columns[j]]);
        let step = slopes.lu().solve(&excess)?;
        for (index, step) in columns.iter().zip(step.iter()) {
            x[*index] -= step.clamp(-0.3, 0.3);
        }
    }
    None
}

/// Wing span and thickness are free, and the other dimensions are given. A grid of
/// both, closed by Newton steps, must find the mass that the optimizer finds.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_small_case_matches_brute_force() {
    let (models, brief) = (models(), brief());
    let mut problem = Problem::new(&brief, Concept::default(), &models).unwrap();
    let start = &problem.starting_points(1).unwrap()[0];
    let mut centre = problem.solve(start).unwrap().x;
    // A little room, so that the given dimensions do not decide the answer.
    for (name, room) in [
        ("tail_span", 0.05),
        ("body_length", 0.05),
        ("boom_diameter", 0.05),
        ("torque_constant", -0.05),
    ] {
        centre[place(name)] += room;
    }
    let free = ["wing_span", "wing_thickness"].map(place);

    const STEPS: i32 = 6;
    let grid: Vec<Vec<f64>> = (-STEPS..=STEPS)
        .flat_map(|i| (0..=STEPS).map(move |j| (i, j)))
        .map(|(i, j)| {
            let mut x = centre.clone();
            x[free[0]] += 0.03 * f64::from(i);
            x[free[1]] = (0.09 + 0.006 * f64::from(j)).ln();
            x
        })
        .collect();
    let brute = in_parallel(&grid, |x| close(&problem, x.clone()))
        .into_iter()
        .flatten()
        .filter(|values| values.worst_violation() < 1e-6)
        .map(|values| values.objective.exp())
        .fold(f64::INFINITY, f64::min);

    let following = FOLLOWING.map(place);
    for (index, x) in centre.iter().enumerate() {
        if !following.contains(&index) && !free.contains(&index) {
            problem.bounds[index] = (*x, *x);
        }
    }
    let best = minimize(
        |x| problem.values(x),
        &centre,
        &problem.bounds,
        MAX_EVALUATIONS,
    );
    let optimized = best.unwrap().values.objective.exp();
    println!("brute force {brute:.5} kg, optimizer {optimized:.5} kg");
    assert!((optimized / brute - 1.0).abs() < 1e-3);
}

#[test]
fn a_zero_voltage_or_safety_factor_is_an_error() {
    let models = models();
    let needs = |brief: &Brief| {
        size(brief, Concept::default(), &models, 1)
            .unwrap_err()
            .to_string()
    };
    let mut flat = brief();
    flat.battery_voltage = 0.0;
    assert_eq!(needs(&flat), "the brief needs a battery voltage above zero");
    let mut weak = brief();
    weak.rules.safety_factor = -1.0;
    assert_eq!(needs(&weak), "the brief needs a safety factor above zero");
}

/// Zero and negative margins are valid rules, so no requirement may divide by the margin.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_looser_static_margin_never_makes_the_aircraft_heavier() {
    let (models, mut brief) = (models(), brief());
    let masses = [0.05, 0.0, -0.02].map(|margin| {
        brief.rules.static_margin = margin;
        let problem = Problem::new(&brief, Concept::default(), &models).unwrap();
        let Found::Best(x) = problem.search(2).unwrap() else {
            panic!("no aircraft with a margin of {margin}");
        };
        problem.values(&x).unwrap().objective.exp()
    });
    assert!(
        masses[1] < masses[0] + 1e-3 && masses[2] < masses[1] + 1e-3,
        "{masses:?}"
    );
}

/// The slopes that the optimizer follows, through every model at once.
#[test]
fn gradients_of_the_whole_aircraft_match_numerical_differences() {
    const STEP: f64 = 1e-5;
    const SLACK: f64 = 1e-3;
    let (models, mut brief) = (models(), brief());
    // With the payload mass and the distance open, there are slopes for every unknown.
    let mut score = Score::new(|flown| flown.payload_mass * flown.distance / flown.energy_used);
    score.payload_mass = Some((1.0, 3.0));
    score.distance = Some((80e3, 120e3));
    brief.goal = Goal::Highest(score);
    let flapped = Concept {
        lift: Lift::Flapped,
        motors: Motors::Two,
        tail: TailShape::Vee,
    };
    for concept in [Concept::default(), flapped] {
        let problem = Problem::new(&brief, concept, &models).unwrap();
        for point in problem.starting_points(4).unwrap() {
            // The logarithm of the burden, and then every requirement.
            let at = |x: &[f64]| {
                let values = problem.values(x).unwrap();
                [vec![values.objective], values.constraints].concat()
            };
            let values = problem.values(&point).unwrap();
            let mut names = vec!["burden"];
            names.extend(
                problem
                    .aircraft(&point)
                    .unwrap()
                    .requirements
                    .iter()
                    .map(|r| r.name),
            );
            let slopes = [vec![values.objective_gradient], values.constraint_gradients].concat();
            let here = at(&point);
            for (index, unknown) in NAMES.iter().enumerate() {
                let moved = |step: f64| {
                    let mut x = point.clone();
                    x[index] += step;
                    at(&x)
                };
                let (above, below) = (moved(STEP), moved(-STEP));
                for (row, name) in names.iter().enumerate() {
                    let forward = (above[row] - here[row]) / STEP;
                    let backward = (here[row] - below[row]) / STEP;
                    // The slope jumps where a load takes over from a thinnest gauge.
                    let (low, high) = (forward.min(backward), forward.max(backward));
                    let slope = slopes[row][index];
                    let slack = SLACK * (1.0 + slope.abs());
                    assert!(
                        (low - slack..=high + slack).contains(&slope),
                        "{name} with {unknown}: {slope} is not in {low} to {high}"
                    );
                }
            }
        }
    }
}

/// A given span holds, and the rest adapts. A little shorter or longer than the best is
/// heavier, and the best itself changes nothing.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_fixed_span_holds_and_the_rest_adapts() {
    let free = lightest(&brief(), 4);
    let best = free.unknowns.wing_span;
    let spans = [0.8, 1.0, 1.2].map(|share| best * share);
    let briefs = spans.map(|span| {
        let mut brief = brief();
        brief.fixed.wing_span = Some(span);
        brief
    });
    let sized = sweep(&briefs, Concept::default(), &models(), 4).unwrap();
    let masses: Vec<f64> = sized
        .iter()
        .zip(spans)
        .map(|(outcome, span)| {
            let Outcome::Solved(aircraft) = outcome else {
                panic!("no aircraft with a span of {span} m");
            };
            assert_eq!(aircraft.design.wing.surface.span, span);
            assert!(aircraft.requirements.iter().all(|r| r.excess < 1e-6));
            aircraft.masses.total()
        })
        .collect();
    println!("{spans:.2?} m, {masses:.3?} kg");
    assert!((masses[1] / free.masses.total() - 1.0).abs() < 1e-5);
    assert!(masses[0] > masses[1] && masses[2] > masses[1]);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_sweep_finds_the_aircraft_that_a_fresh_search_finds() {
    let concept = Concept {
        lift: Lift::Flapped,
        motors: Motors::Two,
        ..Concept::default()
    };
    let briefs = [100e3, 110e3, 120e3].map(|distance| Brief {
        mission: Mission {
            distance,
            ..brief().mission
        },
        style: Style {
            wing: WingStyle::WoodRibs,
            tail: TailStyle::Film,
            body: BodyStyle::WoodFrame,
            landing_gear: true,
        },
        ..brief()
    });
    let sized = sweep(&briefs, concept, &models(), 2).unwrap();
    let Some(Outcome::Solved(farthest)) = sized.last() else {
        panic!("no aircraft at the longest distance");
    };
    let Outcome::Solved(fresh) = size(&briefs[2], concept, &models(), 4).unwrap() else {
        panic!("no aircraft from a fresh search");
    };
    let ratio = farthest.masses.total() / fresh.masses.total();
    assert!((ratio - 1.0).abs() < 1e-3, "{ratio}");
}

/// The wheels, the struts, and their drag worked out by hand.
#[test]
fn a_landing_gear_adds_drag_and_holds_the_propeller_clear() {
    let (models, plain) = (models(), brief());
    let mut geared = plain.clone();
    geared.style.landing_gear = true;
    for motors in [Motors::One, Motors::Two] {
        let concept = Concept {
            motors,
            ..Concept::default()
        };
        let problem = Problem::new(&plain, concept, &models).unwrap();
        let unknowns = problem.unknowns(&problem.starting_points(1).unwrap()[0]);
        let without = evaluate(&plain, concept, &models, &unknowns).unwrap();
        let with = evaluate(&geared, concept, &models, &unknowns).unwrap();

        let (design, drag) = (&with.design, with.performance.drag);
        let shaft = match motors {
            Motors::One => 0.5 * design.body.height,
            Motors::Two => design.body.height,
        };
        let height = (0.5 * design.power.propeller.diameter + 0.03 - shaft).max(0.08);
        let wheel = 0.05 * with.performance.takeoff_mass().cbrt();
        let strut = (height - 0.5 * wheel) / 0.7_f64.cos();
        let area = 0.5 * 2.25 * 0.3 * wheel.powi(2) + 2.0 * strut * wheel / 16.0;
        let pressure = 0.5 * with.cruise.air.density * with.cruise.airspeed.powi(2);
        println!("{height:.3} m high, wheels of {wheel:.3} m");
        assert!((drag.landing_gear / (area * pressure) - 1.0).abs() < 1e-9);

        let before = without.performance.drag;
        assert_eq!(before.landing_gear, 0.0);
        assert!((drag.total() / (before.total() + drag.landing_gear) - 1.0).abs() < 1e-12);
    }
}

/// The numbers that sizing gives back describe the whole aircraft.
#[test]
fn an_aircraft_can_be_made_again_from_its_unknowns() {
    let (models, brief) = (models(), brief());
    let concept = Concept::default();
    let problem = Problem::new(&brief, concept, &models).unwrap();
    let aircraft = problem
        .aircraft(&problem.starting_points(1).unwrap()[0])
        .unwrap();
    let again = evaluate(&brief, concept, &models, &aircraft.unknowns).unwrap();
    assert_eq!(aircraft, again);
}

#[test]
fn a_fixed_number_outside_the_models_is_an_error() {
    let mut brief = brief();
    brief.fixed.wing_span = Some(20.0);
    let error = size(&brief, Concept::default(), &models(), 1).unwrap_err();
    assert_eq!(
        error.to_string(),
        "`wing_span` can be from 0.8 to 12, and not 20"
    );
}

/// A score of one over the mass asks for the same aircraft as the least mass does.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_score_of_low_mass_gives_the_lightest_aircraft() {
    let mut scored = brief();
    scored.goal = Goal::Highest(Score::new(|flown| 1.0 / flown.takeoff_mass));
    let [light, best] = [brief(), scored].map(|brief| lightest(&brief, 4));
    let ratio = best.masses.total() / light.masses.total();
    assert!((ratio - 1.0).abs() < 1e-5, "{ratio}");
}

/// The lightest aircraft for 100 km has some mass. The aircraft that flies the farthest at
/// that mass must fly 100 km.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_farthest_flight_at_the_least_mass_is_the_mission() {
    let light = lightest(&brief(), 4);
    let mut far = brief();
    far.mission.max_takeoff_mass = Some(light.masses.total());
    let mut score = Score::new(|flown| flown.distance);
    score.distance = Some((20e3, 500e3));
    far.goal = Goal::Highest(score);
    let farthest = lightest(&far, 4);
    println!("{:.1} km", farthest.flown.distance / 1e3);
    assert!((farthest.flown.distance / 100e3 - 1.0).abs() < 1e-3);
    let tight = |name: &str| {
        let mut requirements = farthest.requirements.iter();
        requirements.any(|r| r.name == name && r.is_tight())
    };
    assert!(tight("takeoff mass limit") && tight("arrival in time"));
}

#[test]
fn a_score_or_a_range_that_makes_no_sense_is_an_error() {
    let models = models();
    let needs = |change: &dyn Fn(&mut Brief)| {
        let mut brief = brief();
        change(&mut brief);
        let result = size(&brief, Concept::default(), &models, 1);
        result.unwrap_err().to_string()
    };
    let negative = needs(&|brief| brief.goal = Goal::Highest(Score::new(|_| -1.0)));
    assert!(negative.contains("score"), "{negative}");
    let backwards = needs(&|brief| {
        let mut score = Score::new(|flown| flown.distance);
        score.distance = Some((2e5, 1e5));
        brief.goal = Goal::Highest(score);
    });
    assert!(backwards.contains("range of distances"), "{backwards}");
    let twice = needs(&|brief| brief.fixed.distance = Some(1e5));
    assert!(twice.contains("not among the fixed"), "{twice}");
}

/// The aircraft carries what the mission says, as far as the mission says.
#[test]
fn an_aircraft_is_evaluated_on_the_mission_of_the_brief() {
    let (models, mut brief) = (models(), brief());
    let concept = Concept::default();
    let problem = Problem::new(&brief, concept, &models).unwrap();
    let design = problem.unknowns(&problem.starting_points(1).unwrap()[0]);
    let near = evaluate(&brief, concept, &models, &design).unwrap();
    brief.mission.distance *= 2.0;
    brief.mission.time_limit *= 2.0;
    brief.mission.payload.mass = 3.0;
    let far = evaluate(&brief, concept, &models, &design).unwrap();
    assert_eq!(far.flown.distance, 200e3);
    assert_eq!(far.flown.payload_mass, 3.0);
    assert!(far.flown.energy_used > 1.8 * near.flown.energy_used);
}

#[test]
fn a_design_that_cannot_exist_is_an_error() {
    let (models, brief) = (models(), brief());
    let concept = Concept::default();
    let problem = Problem::new(&brief, concept, &models).unwrap();
    let design = problem.unknowns(&problem.starting_points(1).unwrap()[0]);
    for (name, value) in [
        ("wing_span", -1.0),
        ("battery_mass", 0.0),
        ("angle", f64::NAN),
    ] {
        let mut wrong = design;
        wrong[name] = value;
        let error = evaluate(&brief, concept, &models, &wrong).unwrap_err();
        assert!(
            matches!(error, SizingError::NotADesign { name: found, .. } if found == name),
            "{error}"
        );
    }
}

/// NACA 4412 at a chord of 100 and turned by 2 degrees, the way a file may hold it.
#[test]
fn an_airfoil_sets_the_camber_and_the_thickness() {
    let (sin, cos) = 2_f64.to_radians().sin_cos();
    let turned = |[x, y]: [f64; 2]| [100.0 * (x * cos - y * sin), 100.0 * (x * sin + y * cos)];
    let outline = outline(60, 0.12, two_parabolas(0.04, 0.4));
    let outline: Vec<_> = outline.into_iter().map(turned).collect();
    let named = Brief {
        airfoil: Airfoil::from_outline("NACA 4412", &outline).unwrap().into(),
        ..brief()
    };
    let mut fixed = brief();
    (fixed.fixed.wing_camber, fixed.fixed.wing_thickness) = (Some(0.04), Some(0.12));
    let [named_mass, fixed_mass] = [&named, &fixed].map(|brief| lightest(brief, 2).masses.total());
    assert!((named_mass / fixed_mass - 1.0).abs() < 5e-4);

    let both = Brief {
        fixed: fixed.fixed,
        ..named
    };
    let error = size(&both, Concept::default(), &models(), 1).unwrap_err();
    assert!(
        error.to_string().contains("either an airfoil or a fixed"),
        "{error}"
    );
}
