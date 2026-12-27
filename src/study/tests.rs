//! Checks of the comparison. Run them with `cargo test --release`.

use super::*;
use crate::aero::{Aerodynamics, Grid};
use crate::design::{Lift, Motors};
use crate::material::Properties;
use crate::mission::{Mission, Payload, Rules};
use crate::power::PowerModel;
use crate::sizing::Avionics;
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};
use crate::updates::MassUpdates;

/// 2 kg over 100 km in an hour, against a wind of 5 m/s.
pub(crate) fn brief() -> Brief {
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

pub(crate) fn models() -> Models {
    Models {
        aerodynamics: Aerodynamics::new(Grid::COARSE).unwrap(),
        power: PowerModel::new().unwrap(),
    }
}

pub(crate) fn entry(name: &str, lift: Lift, motors: Motors) -> Entry {
    Entry {
        name: name.to_owned(),
        concept: Concept {
            lift,
            motors,
            ..Concept::default()
        },
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn one_concept_under_two_names_is_a_tie() {
    let entries = ["a", "b"].map(|name| entry(name, Lift::Plain, Motors::One));
    let study = compare(&brief(), &entries, &models(), 4).unwrap();
    let second = &study.ranked[1];
    println!("{:?} behind, mass {:?}", second.behind, second.mass);
    assert!(second.ties());
    assert_eq!(study.winner(), None);
    // The errors are the same, so they cancel.
    assert_eq!(second.behind.high, 0.0);
    assert!(second.mass.high > second.mass.low + 0.5);
}

/// Flap servos of 2 kg, or half of that at the light end, can never pay for themselves.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_concept_with_a_heavy_handicap_loses() {
    let mut brief = brief();
    brief.avionics.flap_mass = 2.0;
    let entries = [
        entry("flaps", Lift::Flapped, Motors::One),
        entry("plain", Lift::Plain, Motors::One),
    ];
    let study = compare(&brief, &entries, &models(), 4).unwrap();
    let behind = study.ranked[1].behind;
    println!("{behind:?}");
    assert_eq!(study.winner().unwrap().entry.name, "plain");
    // The range has a width, and the servos make most of it.
    assert!(behind.low < behind.value - 0.5 && behind.value + 0.5 < behind.high);
    assert_eq!(study.ranked[1].drivers[0].input, "allowance.flap_hardware");
}

/// Plain wings just miss this stall speed, by less than the range of their greatest lift.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_concept_that_just_fails_leaves_no_winner() {
    let mut brief = brief();
    brief.mission.stall_speed = 9.0;
    let entries = [
        entry("plain", Lift::Plain, Motors::One),
        entry("flaps", Lift::Flapped, Motors::One),
    ];
    let study = compare(&brief, &entries, &models(), 4).unwrap();
    let failure = &study.failed[0];
    println!("{failure:?}");
    assert_eq!(failure.entry.name, "plain");
    assert!(
        failure
            .flies_with
            .contains(&"max_lift.section at its high end".to_owned())
    );
    assert!(!study.is_tie());
    assert_eq!(study.winner(), None);
}

/// No aircraft in the ranges of the model can lift flap servos of 200 kg.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_concept_that_fails_by_far_leaves_a_winner() {
    let mut brief = brief();
    brief.avionics.flap_mass = 200.0;
    let entries = [
        entry("plain", Lift::Plain, Motors::One),
        entry("flaps", Lift::Flapped, Motors::One),
    ];
    let study = compare(&brief, &entries, &models(), 2).unwrap();
    println!("{:?}", study.failed);
    assert!(study.failed[0].is_certain());
    assert_eq!(study.winner().unwrap().entry.name, "plain");
}

/// The tails share nearly all uncertainty, so the range of their difference is grams wide.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_lead_of_a_few_grams_is_a_tie() {
    let mut easy = brief();
    easy.mission.distance = 20e3;
    easy.mission.time_limit = 1200.0;
    let mut calm = brief();
    calm.mission.distance = 50e3;
    calm.mission.headwind = 0.0;
    calm.mission.stall_speed = 9.0;
    let level = entry("level", Lift::Plain, Motors::One);
    let mut vee = level.clone();
    vee.concept.tail = TailShape::Vee;
    let models = models();
    for brief in [easy, calm] {
        let entries = [level.clone(), vee.clone()];
        let study = compare(&brief, &entries, &models, 4).unwrap();
        println!("{:?}", study.ranked[1].behind);
        assert_eq!(study.winner(), None);
    }
}

/// A harder mission cannot make the lightest possible aircraft lighter. With these inputs
/// alone, the changes combined by [`spread`] say that it does.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_low_end_of_the_mass_rises_with_the_distance() {
    const LIGHTER: [(&str, Bound); 4] = [
        ("battery.energy_per_mass", Bound::High),
        ("fittings.share", Bound::Low),
        ("allowance.as_built", Bound::Low),
        ("surface.section_drag", Bound::Low),
    ];
    let models = models();
    let [near, far] = [200e3, 280e3].map(|distance| {
        let mut brief = brief();
        // The same speed over the ground.
        brief.mission.time_limit *= distance / brief.mission.distance;
        brief.mission.distance = distance;
        let solved = solve(&brief, &models, entry("flaps", Lift::Flapped, Motors::One));
        let mut shifts = shifts(&brief, &models, &[solved.entry.concept]);
        shifts.retain(|shift| LIGHTER.iter().any(|(name, _)| *name == shift.name));
        let changes = in_parallel(&shifts, |shift| {
            // The other ends ground the aircraft, which takes long to find out.
            if LIGHTER.contains(&(shift.name.as_str(), shift.bound)) {
                solved.change_with(shift, &brief, &models).unwrap()
            } else {
                0.0
            }
        });
        let low = solved.low_mass(&shifts, &changes, &brief, &models).unwrap();
        let shares = changes
            .iter()
            .map(|change| ratio(*change, solved.mass).ln());
        let combined = spread(shares, solved.mass).low;
        println!(
            "{:.2} kg, low {low:.2}, combined {combined:.2}",
            solved.mass
        );
        [low, combined]
    });
    assert!(near[0] < far[0] && near[1] > far[1]);
}

/// The high end of each input makes an aircraft with flaps and two motors heavier or
/// lighter, as its name says. The low end does the opposite.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn each_input_moves_the_mass_the_right_way() {
    const HEAVIER: [&str; 14] = [
        "allowance.as_built",
        "allowance.motor_pods",
        "allowance.flap_hardware",
        "fittings.share",
        "surface.drag",
        "surface.section_drag",
        "surface.flap_gap",
        "body.drag",
        "pod.drag",
        "pod.diameter",
        "propeller.torque",
        "propeller_mass.coefficient",
        "controller_mass.coefficient",
        "no_load_torque.coefficient",
    ];
    const LIGHTER: [&str; 6] = [
        "max_lift.wing",
        "max_lift.section",
        "max_lift.flap",
        "motor_constant.coefficient",
        "controller.efficiency",
        "battery.energy_per_mass",
    ];
    let (brief, models) = (brief(), models());
    let solved = solve(&brief, &models, entry("f2", Lift::Flapped, Motors::Two));
    let mut shifts = shifts(&brief, &models, &[solved.entry.concept]);
    shifts.retain(|s| HEAVIER.contains(&s.name.as_str()) || LIGHTER.contains(&s.name.as_str()));
    assert_eq!(shifts.len(), 2 * (HEAVIER.len() + LIGHTER.len()));
    let changes = in_parallel(&shifts, |shift| {
        solved.change_with(shift, &brief, &models).unwrap()
    });
    for (shift, change) in shifts.iter().zip(changes) {
        println!("{:28} {:?} {change:+.4} kg", shift.name, shift.bound);
        let up = HEAVIER.contains(&shift.name.as_str()) == (shift.bound == Bound::High);
        assert!(if up { change > 1e-4 } else { change < -1e-4 });
    }
}

/// The uncertainty of an airfoil or a propeller is not shared between different ones.
#[test]
fn separate_errors_move_only_the_concepts_with_that_part() {
    let concept = |lift, motors| Concept {
        lift,
        motors,
        ..Concept::default()
    };
    let plain = concept(Lift::Plain, Motors::One);
    let flapped = concept(Lift::Flapped, Motors::One);
    let shifts = shifts(&brief(), &models(), &[plain, flapped]);
    let owners = |name: &str| {
        let ends = shifts.iter().filter(|shift| shift.name == name);
        let mut owners: Vec<_> = ends.map(|shift| shift.affects).collect();
        owners.dedup();
        owners
    };
    for name in ["surface.section_drag", "max_lift.section"] {
        let expected = [Affects::Wings(Lift::Plain), Affects::Wings(Lift::Flapped)];
        assert_eq!(owners(name), expected);
        assert!(!expected[0].includes(flapped));
    }
    let of_drive = [
        "motor_constant.coefficient",
        "no_load_torque.coefficient",
        "greatest_torque.coefficient",
        "propeller.torque",
        "propeller_mass.coefficient",
        "controller_mass.coefficient",
    ];
    for name in of_drive {
        assert_eq!(owners(name), [Affects::Drives(Motors::One)]);
    }
    assert_eq!(owners("fittings.share"), [Affects::All]);
}

/// The climb takes all but 0.1 s of the hour, so a slower climb is not a valid mission.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_mission_at_the_edge_still_has_costs() {
    let mut brief = brief();
    brief.mission.climb_rate = 0.1;
    brief.mission.climb_height = 359.99;
    brief.mission.battery_reserve = 0.1;
    let models = models();
    let solved = solve(&brief, &models, entry("plain", Lift::Plain, Motors::One));
    let costs = solved.costs(&brief, &models).unwrap().unwrap();
    assert!(costs.iter().any(|cost| cost.name == "time limit"));
}

fn solve(brief: &Brief, models: &Models, entry: Entry) -> Solved {
    let problem = Problem::new(brief, entry.concept, models).unwrap();
    let Found::Lightest(x) = problem.search(4).unwrap() else {
        panic!("no aircraft");
    };
    let aircraft = problem.sized(&x).unwrap();
    Solved {
        mass: aircraft.masses.total(),
        entry,
        aircraft,
        x,
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_mission_too_far_for_every_concept_has_no_winner() {
    let mut brief = brief();
    brief.mission.distance = 1200e3;
    brief.mission.time_limit = 48.0 * 3600.0;
    let entries = [entry("plain", Lift::Plain, Motors::One)];
    let study = compare(&brief, &entries, &models(), 2).unwrap();
    assert_eq!(study.winner(), None);
    assert_eq!(study.failed[0].limiting[0].name, "battery energy");
}

/// Every cost, for the lightest and the most different concept, against sizing again
/// with the number a little lower and higher.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn costs_match_sizing_again() {
    // The climb rate costs so little that a search that stops a milligram early would hide
    // it at a smaller step.
    const STEP: f64 = 2e-2;
    let (brief, models) = (brief(), models());
    let mut wrong = Vec::new();
    for concept in [
        entry("plain", Lift::Plain, Motors::One),
        entry("flaps, two motors", Lift::Flapped, Motors::Two),
    ] {
        let solved = solve(&brief, &models, concept.clone());
        let costs = solved.costs(&brief, &models).unwrap().unwrap();
        let again = in_parallel(&costs, |cost| {
            let mut numbers = MISSION_NUMBERS.iter().chain(&RULE_NUMBERS);
            let number = numbers.find(|n| n.name == cost.name).unwrap();
            let mass_at = |share: f64| {
                let mut brief = brief.clone();
                *(number.place)(&mut brief) = cost.value * (1.0 + share);
                let problem = Problem::new(&brief, concept.concept, &models).unwrap();
                let best = problem.search_near(&solved.x).unwrap();
                best.values.objective.exp()
            };
            (mass_at(STEP) - mass_at(-STEP)) / (2.0 * STEP * cost.value)
        });
        println!("{}, {:.3} kg", concept.name, solved.mass);
        for (cost, again) in costs.iter().zip(again) {
            let per_percent = again * cost.value * 0.01;
            println!(
                "{:26} {:>9.5} kg for 1%, again {per_percent:>9.5}",
                cost.name,
                cost.per_percent()
            );
            if (cost.per_unit / again - 1.0).abs() > 0.01 {
                wrong.push(cost.name);
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:?}");
}

#[test]
#[ignore = "timing needs a release build and an idle machine"]
fn four_concepts_take_under_four_minutes() {
    let start = std::time::Instant::now();
    let entries = [
        entry("a", Lift::Plain, Motors::One),
        entry("b", Lift::Plain, Motors::Two),
        entry("c", Lift::Flapped, Motors::One),
        entry("d", Lift::Flapped, Motors::Two),
    ];
    compare(&brief(), &entries, &models(), 16).unwrap();
    let seconds = start.elapsed().as_secs_f64();
    println!("four concepts take {seconds:.1} s");
    assert!(seconds < 240.0);
}

#[test]
fn a_shift_that_grounds_only_the_lightest_leaves_a_tie() {
    const NEVER: f64 = f64::INFINITY;
    // Two aircraft of 8 kg and 7 kg, and what one input adds to each.
    let behind = |mass: f64, lightest: f64| {
        let change = relative(ratio(mass, 8.0), ratio(lightest, 7.0));
        above(7.0, spread([change].into_iter(), 8.0))
    };
    assert_eq!(behind(0.2, NEVER).low, -NEVER);
    assert_eq!(behind(NEVER, 0.2).low, 1.0);
    assert_eq!(behind(NEVER, 0.2).high, NEVER);
    assert_eq!(
        (behind(NEVER, NEVER).low, behind(NEVER, NEVER).high),
        (1.0, 1.0)
    );
}

#[test]
fn a_range_has_no_negative_mass_and_counts_each_input_once() {
    // Two inputs that each take off or add most of the mass.
    let wide = spread([-2.0, 2.0, -2.0, 2.0].into_iter(), 10.0);
    assert!(wide.low > 0.0 && wide.high > 100.0, "{wide:?}");
    // Both ends of one input make the aircraft heavier.
    let same_way = spread([0.1, 0.2].into_iter(), 1.0);
    assert_eq!(same_way.low, 1.0);
    assert!((same_way.high.ln() - 0.2).abs() < 1e-12);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn trades_follow_the_mission_and_match_a_fresh_sizing() {
    let (brief, models) = (brief(), models());
    let entries = [entry("flaps", Lift::Flapped, Motors::One)];
    let study = compare(&brief, &entries, &models, 8).unwrap();
    let start = std::time::Instant::now();
    let trades = trades(&brief, &study, &models).unwrap();
    println!("{:.1} s for one concept", start.elapsed().as_secs_f64());
    let names: Vec<_> = trades.iter().map(|trade| trade.name).collect();
    assert_eq!(names, ["distance", "stall speed", "time limit"]);
    for trade in &trades {
        let masses: Vec<f64> = trade.curves[0].masses.iter().map(|m| m.unwrap()).collect();
        println!("{} {masses:.3?}", trade.name);
        let rises = trade.name == "distance";
        assert!(masses.windows(2).all(|pair| (pair[1] > pair[0]) == rises));
    }
    let mut far = brief.clone();
    far.mission.distance *= 1.2;
    let again = compare(&far, &entries, &models, 8).unwrap().ranked[0]
        .mass
        .value;
    let curve = trades[0].curves[0].masses[4].unwrap();
    assert!((curve / again - 1.0).abs() < 1e-3, "{curve} {again}");
}

/// The expected mass is that of a fresh search at the longest distance.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_trade_finds_the_aircraft_that_a_fresh_search_finds() {
    let (mut brief, models) = (brief(), models());
    brief.style = Style {
        wing: WingStyle::WoodRibs,
        tail: TailStyle::Film,
        body: BodyStyle::WoodFrame,
        landing_gear: true,
    };
    let entries = [entry("flaps", Lift::Flapped, Motors::Two)];
    let study = compare(&brief, &entries, &models, 2).unwrap();
    let trades = trades(&brief, &study, &models).unwrap();
    let distance = trades.iter().find(|t| t.name == "distance").unwrap();
    let mass = distance.curves[0].masses[4].unwrap();
    assert!((mass - 8.597).abs() < 0.01, "{mass}");
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_mission_without_payload_mass_has_costs() {
    let mut brief = brief();
    brief.mission.payload.mass = 0.0;
    let models = models();
    let solved = solve(&brief, &models, entry("plain", Lift::Plain, Motors::One));
    let costs = solved.costs(&brief, &models).unwrap().unwrap();
    assert!(costs.iter().any(|cost| cost.name == "distance"));
}
