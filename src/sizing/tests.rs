//! Checks of the whole sizing. Run them with `cargo test --release`.

use nalgebra::{SMatrix, SVector};

use super::*;
use crate::aero::Grid;
use crate::design::{Motors, TailShape};
use crate::mass::SourceId;
use crate::material::Properties;
use crate::mission::{Mission, Payload, Rules};
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};
use crate::updates::{KnownMass, MassUpdates};

/// 2 kg over 100 km in an hour, against a wind of 5 m/s.
fn brief() -> Brief {
    Brief {
        mission: Mission {
            payload: Payload {
                mass: 2.0,
                size: [0.3, 0.12, 0.12],
            },
            distance: 100e3,
            time_limit: 3600.0,
            headwind: 5.0,
            stall_speed: 12.0,
            climb_rate: 2.0,
            climb_height: 120.0,
            altitude: 0.0,
            temperature: 288.15,
            battery_reserve: 0.2,
        },
        rules: Rules::default(),
        style: Style {
            wing: WingStyle::Shell,
            tail: TailStyle::Shell,
            body: BodyStyle::Shell,
            landing_gear: false,
        },
        properties: Properties::standard(),
        avionics: Avionics {
            mass: 0.35,
            power: 10.0,
            flap_mass: 0.08,
        },
        battery_voltage: 25.2,
        updates: MassUpdates::default(),
    }
}

fn models() -> Models {
    Models {
        aerodynamics: Aerodynamics::new(Grid::COARSE).unwrap(),
        power: PowerModel::new().unwrap(),
    }
}

fn lightest(brief: &Brief, starts: usize) -> Sized {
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
        let unknowns = problem.in_units(&problem.starting_points(1).unwrap()[0]);
        problem.aircraft.evaluate(&unknowns).unwrap().design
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
        let state = problem
            .aircraft
            .evaluate(&problem.in_units(&point))
            .unwrap();
        let [drag, other] = [&models.aerodynamics, &shifted].map(|model| {
            let forces = model.forces(&state.design, &state.cruise).unwrap();
            forces.induced_drag
        });
        assert!((drag / other - 1.0).abs() < 0.05, "{drag} N and {other} N");
    }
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
        let unknowns = problem.in_units(&problem.starting_points(1).unwrap()[0]);
        let [airspeed, _, _, cruise_speed, climb_speed, ..] = unknowns;
        let state = problem.aircraft.evaluate(&unknowns).unwrap();
        let (design, air) = (&state.design, brief.mission.air());
        let excess = |name: &str| {
            let mut found = state.requirements().filter(|r| r.name == name);
            found.next().expect(name).excess
        };
        let near = |name: &str, expected: f64| {
            let actual = excess(name);
            assert!(
                (actual - expected).abs() < 1e-9,
                "{name}: {actual} is not {expected}"
            );
        };

        let forces = models.aerodynamics.forces(design, &state.cruise).unwrap();
        let weight = forces.lift;
        let mass = weight / 9.80665;
        let run = |shaft_speed| {
            let power = &models.power;
            power
                .operate(&design.power, motors, air, airspeed, shaft_speed)
                .unwrap()
        };
        let (cruise, climb) = (run(cruise_speed), run(climb_speed));
        let mut drag = forces.drag();
        if motors == Motors::Two {
            // Two housings of 9 cm for a 1 kg motor, with a drag coefficient of 0.2.
            let diameter = 0.09 * design.power.motor.mass.cbrt();
            let area = 0.5 * std::f64::consts::PI * diameter.powi(2);
            drag += 0.2 * area * 0.5 * air.density * airspeed.powi(2);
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
        let centre = state.masses.centre_of_gravity().unwrap()[0];
        assert!(forces.moment_about(centre).abs() < 1e-9 * weight);
        near("takeoff mass adds up", state.masses.total() / mass - 1.0);
        let place = |name: &str| {
            let mut parts = state.masses.items.iter();
            parts.find(|item| item.name.0 == name).expect(name).position[0]
        };
        // Half of the 0.3 m payload, and half of the 0.12 m avionics.
        assert!((place("avionics") - place("payload") - 0.21).abs() < 1e-9);
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_answer_does_not_depend_on_the_start() {
    let (brief, models) = (brief(), models());
    let problem = Problem::new(&brief, Concept::default(), &models).unwrap();
    let points = problem.starting_points(100).unwrap();
    let masses: Vec<f64> = in_parallel(&points, |start| problem.solve(start))
        .into_iter()
        .flatten()
        .map(|best| problem.sized(&best.x).unwrap().masses.total())
        .collect();
    let best = masses.iter().copied().fold(f64::INFINITY, f64::min);
    let agree = masses.iter().filter(|mass| **mass < best * 1.001).count();
    println!("{agree} of 100 starts agree on {best:.4} kg");
    assert!(agree >= 95);
}

#[test]
#[ignore = "timing needs a release build and an idle machine"]
fn one_concept_takes_under_a_minute() {
    let start = std::time::Instant::now();
    lightest(&brief(), 100);
    let seconds = start.elapsed().as_secs_f64();
    println!("100 starts take {seconds:.1} s");
    assert!(seconds < 60.0);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn headwind_and_known_masses_make_the_whole_aircraft_heavier() {
    let calm = Brief {
        mission: Mission {
            headwind: 0.0,
            ..brief().mission
        },
        ..brief()
    };
    let plain = lightest(&brief(), 4);
    assert!(lightest(&calm, 4).masses.total() < 0.98 * plain.masses.total());

    // A body that weighs 0.2 kg more than calculated.
    let body: f64 = plain
        .masses
        .items
        .iter()
        .filter(|item| item.name.0.starts_with("body"))
        .map(|item| item.mass)
        .sum();
    let with_body = |sized: &Sized, mass: f64| {
        let known = KnownMass {
            part: "body".to_owned(),
            mass,
            source: SourceId("a scale".to_owned()),
        };
        let updates = MassUpdates::new(&sized.calculated, vec![known]).unwrap();
        lightest(&Brief { updates, ..brief() }, 4)
    };
    let updated = with_body(&plain, body + 0.2);
    assert!(plain.requirements.iter().all(|r| r.excess < 1e-6));
    let growth = updated.masses.total() - plain.masses.total();
    println!("0.2 kg more body makes the aircraft {growth:.3} kg heavier");
    assert!(growth > 0.25);

    // A second weighing starts from the aircraft that the first one gave.
    let again = with_body(&updated, body + 0.2);
    let change = again.masses.total() / updated.masses.total() - 1.0;
    assert!(change.abs() < 0.01, "{change}");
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
    assert_eq!(aircraft.at_model_limit, ["wing taper", "wing camber"]);
}

/// The search that explains a failure also finds the lightest aircraft, if there is one.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_late_success_is_still_the_lightest() {
    let (models, brief) = (models(), brief());
    let problem = Problem::new(&brief, Concept::default(), &models).unwrap();
    let points = problem.starting_points(4).unwrap();
    let Found::Lightest(late) = problem.nothing(&points).unwrap() else {
        panic!("no aircraft");
    };
    let late = problem.sized(&late).unwrap();
    let ratio = late.masses.total() / lightest(&brief, 4).masses.total();
    println!("late success is {ratio:.4} times as heavy");
    assert!(ratio < 1.01);
}

/// A climb of 1000 s leaves at most 8 m/s over the ground for 8 km.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_long_climb_ends_before_arrival() {
    let brief = long_climb(8e3);
    let aircraft = lightest(&brief, 4);
    let ground_speed = aircraft.cruise.airspeed - 5.0;
    println!(
        "{:.2} kg at {ground_speed:.1} m/s over the ground",
        aircraft.masses.total()
    );
    assert!(ground_speed * 1000.0 < 8e3 * (1.0 + 1e-6));
}

/// At 12 m/s, the stall speed, a climb of 1000 s covers 7 km against the wind.
#[test]
fn a_distance_too_short_for_the_climb_is_an_error() {
    let result = size(&long_climb(6e3), Concept::default(), &models(), 1);
    assert!(matches!(result, Err(SizingError::Mission(_))), "{result:?}");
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
    assert!(matches!(result, Err(SizingError::Mission(_))), "{result:?}");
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
    // 48 hours leave time to fly at any speed, but 12 hours need 33 m/s. The
    // smallest total of misses also lets the aircraft stall faster.
    assert_eq!(limiting(48.0), ["battery energy"]);
    assert_eq!(
        limiting(12.0),
        ["stall speed", "arrival in time", "battery energy"]
    );
}

/// Places among the unknowns.
const SPAN: usize = 5;
const THICKNESS: usize = 8;
const TAIL_SPAN: usize = 12;
const BODY_LENGTH: usize = 13;
const BOOM_DIAMETER: usize = 14;
const TORQUE_CONSTANT: usize = 16;

/// These unknowns follow from the requirements below, once the others are given.
const FOLLOWING: [usize; 7] = [1, 2, 3, 4, 6, 10, 19];
const HELD: [&str; 7] = [
    "takeoff mass adds up",
    "thrust in cruise",
    "climb rate",
    "battery energy",
    "stall speed",
    "battery behind the nose",
    "battery in front of the payload",
];

/// Newton steps on the requirements, which `slsqp` has no part in.
fn close(problem: &Problem, mut x: Vec<f64>) -> Option<Values> {
    for _ in 0..20 {
        let names: Vec<_> = problem
            .aircraft
            .evaluate(&problem.in_units(&x))
            .ok()?
            .requirements()
            .map(|r| r.name)
            .collect();
        let rows = HELD.map(|held| names.iter().position(|name| *name == held).unwrap());
        let values = problem.values(&x)?;
        let excess = SVector::<f64, 7>::from_fn(|i, _| values.constraints[rows[i]]);
        if excess.amax() < 1e-9 {
            return Some(values);
        }
        let slopes = SMatrix::<f64, 7, 7>::from_fn(|i, j| {
            values.constraint_gradients[rows[i]][FOLLOWING[j]]
        });
        let step = slopes.lu().solve(&excess)?;
        for (index, step) in FOLLOWING.iter().zip(step.iter()) {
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
    centre[TAIL_SPAN] += 0.05;
    centre[BODY_LENGTH] += 0.05;
    centre[BOOM_DIAMETER] += 0.05;
    centre[TORQUE_CONSTANT] -= 0.05;

    const STEPS: i32 = 6;
    let grid: Vec<Vec<f64>> = (-STEPS..=STEPS)
        .flat_map(|i| (0..=STEPS).map(move |j| (i, j)))
        .map(|(i, j)| {
            let mut x = centre.clone();
            x[SPAN] += 0.03 * f64::from(i);
            x[THICKNESS] = (0.09 + 0.006 * f64::from(j)).ln();
            x
        })
        .collect();
    let brute = in_parallel(&grid, |x| close(&problem, x.clone()))
        .into_iter()
        .flatten()
        .filter(|values| values.worst_violation() < 1e-6)
        .map(|values| values.objective.exp())
        .fold(f64::INFINITY, f64::min);

    for (index, x) in centre.iter().enumerate() {
        if !FOLLOWING.contains(&index) && index != SPAN && index != THICKNESS {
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
    let models = crate::study::tests::models();
    let mut brief = crate::study::tests::brief();
    let concept =
        crate::study::tests::entry("", crate::design::Lift::Plain, crate::design::Motors::One)
            .concept;
    let masses = [0.05, 0.0, -0.02].map(|margin| {
        brief.rules.static_margin = margin;
        let problem = Problem::new(&brief, concept, &models).unwrap();
        let Found::Lightest(x) = problem.search(2).unwrap() else {
            panic!("no aircraft with a margin of {margin}");
        };
        problem.values(&x).unwrap().objective.exp()
    });
    assert!(
        masses[1] < masses[0] + 1e-3 && masses[2] < masses[1] + 1e-3,
        "{masses:?}"
    );
}
