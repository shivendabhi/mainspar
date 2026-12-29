//! Checks of the comparison. Run them with `cargo test --release`.

use std::sync::Arc;

use super::sensitivity::NUMBERS;
use super::*;
use crate::aero::Airfoil;
use crate::corrections::{BetterNumber, Quantity};
use crate::design::{Lift, Motors, TailShape};
use crate::fixtures::{brief, models};
use crate::goal::Score;
use crate::mass::SourceId;
use crate::parallel::in_parallel;
use crate::sizing::{Unknowns, evaluate};

fn entry(name: &str, lift: Lift, motors: Motors) -> Entry {
    Entry {
        name: name.to_owned(),
        concept: Concept {
            lift,
            motors,
            ..Concept::default()
        },
    }
}

/// A camber line of two parabolas that meet at `peak`, with the thickness of a NACA airfoil.
fn airfoil(name: &str, camber: f64, peak: f64, thickness: f64) -> Arc<Airfoil> {
    let outline: Vec<_> = (-40_i32..=40)
        .map(|i| {
            let x = 0.5 * (1.0 - (f64::from(i) * std::f64::consts::PI / 40.0).cos());
            let from_peak = (x - peak) / if x < peak { peak } else { 1.0 - peak };
            let half = thickness * Airfoil::generic().half_thickness(x);
            let side = if i <= 0 { half } else { -half };
            [x, camber * (1.0 - from_peak * from_peak) + side]
        })
        .collect();
    Arc::new(Airfoil::from_outline(name, &outline).unwrap())
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn airfoils_tie_lose_or_are_not_judged() {
    let candidates = [
        airfoil("thick", 0.03, 0.4, 0.18),
        airfoil("close", 0.024, 0.4, 0.092),
        airfoil("bent at the rear", 0.045, 0.85, 0.10),
        airfoil("flat", 0.0, 0.4, 0.12),
    ];
    let study = airfoils(&brief(), Concept::default(), &models(), &candidates, 2).unwrap();
    for own in &study.ranked {
        println!("{} {:.3} {:?}", own.airfoil.name(), own.merit, own.tie);
    }
    println!("{:?} {:?}", study.not_judged, study.failed);
    let names: Vec<_> = study.ranked.iter().map(|own| own.airfoil.name()).collect();
    assert_eq!(names, ["NACA four-digit", "close", "thick"]);
    let [best, close, thick] = &study.ranked[..] else {
        unreachable!()
    };
    assert_eq!(best.behind, 0.0);
    assert!(close.behind < 0.4 && thick.behind > 1.0 && thick.tie.is_none());
    let tie = close.tie.unwrap();
    assert!(tie.merit_when_rough.unwrap() > tie.merit_at_low_reynolds.unwrap());
    assert!(tie.merit_at_low_reynolds.unwrap() > close.merit);
    let reasons = study.not_judged.iter().map(|(own, why)| (own.name(), why));
    let [(rear, unsure), (flat, outside)] = reasons.collect::<Vec<_>>()[..] else {
        panic!("{:?}", study.not_judged);
    };
    assert_eq!([rear, flat], ["bent at the rear", "flat"]);
    assert!(unsure.contains("confidence"), "{unsure}");
    assert!(outside.contains("wing_camber"), "{outside}");
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_changed_airfoil_is_kept_only_when_it_is_worth_it() {
    let models = models();
    let starts = [
        airfoil("much camber", 0.045, 0.3, 0.092),
        airfoil("little camber", 0.025, 0.3, 0.092),
    ];
    let found = in_parallel(&starts, |start| {
        let mut brief = brief();
        brief.airfoil = start.clone();
        brief.mission.payload.mass = 0.3;
        brief.mission.distance = 30e3;
        brief.mission.stall_speed = 8.0;
        custom_airfoil(&brief, Concept::default(), &models, &[], 1).unwrap()
    });
    let [kept, refused] = &found[..] else {
        unreachable!()
    };
    assert_eq!(kept.against, [""; 0]);
    assert!(kept.merit < 0.99 * kept.start_merit);
    assert!(kept.merit_with_predicted_lift.unwrap() <= kept.merit);
    assert!(refused.merit < refused.start_merit);
    let reasons = refused.against.join(", ");
    assert!(reasons.contains("15% of the airfoil drag"), "{reasons}");
    assert!(reasons.contains("NACA four-digit"), "{reasons}");
}

/// Better numbers that agree with the models change nothing, and must not cancel the trials.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn better_numbers_leave_the_ties_alone() {
    let (mut brief, models, concept) = (brief(), models(), Concept::default());
    let candidates = [airfoil("close", 0.024, 0.4, 0.092)];
    let before = airfoils(&brief, concept, &models, &candidates, 2).unwrap();
    let aircraft = &before.ranked[0].aircraft;
    let number = |quantity, value| BetterNumber {
        quantity,
        value,
        source: SourceId("the same model".to_owned()),
    };
    let numbers = vec![
        number(Quantity::Drag, aircraft.performance.drag.total()),
        number(Quantity::StallLift, aircraft.performance.stall.lift()),
    ];
    let own = brief.clone();
    (brief.corrections).add(&own, concept, &aircraft.unknowns, numbers);
    let after = airfoils(&brief, concept, &models, &candidates, 2).unwrap();
    for (before, after) in before.ranked.iter().zip(&after.ranked) {
        let [before, after] = [before, after].map(|own| own.tie.unwrap().merit_when_rough.unwrap());
        println!("{before} {after}");
        assert!((before / after - 1.0).abs() < 1e-3);
    }
    assert_eq!(after.ranked.len(), 2);
}

/// The generic airfoil has to be at least 12% thick with flaps, because the model is not sure
/// about thinner ones.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_thin_airfoil_can_have_flaps() {
    let thin = airfoil("thin", 0.035, 0.4, 0.10);
    let concept = Concept {
        lift: Lift::Flapped,
        ..Concept::default()
    };
    let study = airfoils(&brief(), concept, &models(), &[thin], 2).unwrap();
    println!("{:?}", study.not_judged);
    assert!(
        study
            .not_judged
            .iter()
            .all(|(_, why)| !why.contains("wing_thickness"))
    );
}

/// The model is sure of these airfoils, so the mission is at fault.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn no_airfoil_flies_a_mission_that_is_too_far() {
    let mut brief = brief();
    brief.mission.distance = 5e6;
    brief.mission.time_limit = 1e5;
    let candidates = [airfoil("own", 0.024, 0.4, 0.092)];
    let study = airfoils(&brief, Concept::default(), &models(), &candidates, 2).unwrap();
    println!("{:?} {:?}", study.not_judged, study.failed);
    assert_eq!((study.ranked.len(), study.failed.len()), (0, 2));
    assert!(
        study
            .failed
            .iter()
            .all(|(_, limiting)| !limiting.is_empty())
    );
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn one_concept_under_two_names_is_a_tie() {
    let entries = ["a", "b"].map(|name| entry(name, Lift::Plain, Motors::One));
    let study = compare(&brief(), &entries, &models(), 4).unwrap();
    let second = &study.ranked[1];
    println!("{:?} behind, mass {:?}", second.behind, second.merit);
    assert!(study.ranked.iter().all(|contender| study.ties(contender)));
    assert_eq!(study.winner(), None);
    // The errors are the same, so they cancel.
    assert_eq!(second.behind.high, 0.0);
    assert!(second.merit.high > second.merit.low + 0.5);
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
    brief.mission.stall_speed = 8.7;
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
    assert!(!study.ranked.iter().any(|contender| study.ties(contender)));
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
    let [near, far] = [235e3, 274e3].map(|distance| {
        let mut brief = brief();
        // The same speed over the ground.
        brief.mission.time_limit *= distance / brief.mission.distance;
        brief.mission.distance = distance;
        let solved = solve(&brief, &models, entry("flaps", Lift::Flapped, Motors::One));
        let mut inputs = Input::all(&brief, &models, &[solved.entry.concept]);
        let lighter = |input: &Input| LIGHTER.into_iter().find(|(name, _)| *name == input.name);
        inputs.retain(|input| lighter(input).is_some());
        // The other ends ground the aircraft, which takes long to find out.
        let changes = in_parallel(&inputs, |input| {
            let (_, bound) = lighter(input).unwrap();
            let change = solved.change(input, bound, &brief, &models).unwrap();
            BOUNDS.map(|end| if end == bound { change } else { 0.0 })
        });
        let moved = Moved {
            solved: &solved,
            changes: &changes,
        };
        let low = moved.low_burden(&inputs, &brief, &models).unwrap();
        let shares = moved.growths().map(|ends| ends.map(f64::ln));
        let combined = spread(shares, solved.burden).low;
        println!(
            "{:.2} kg, low {low:.2}, combined {combined:.2}",
            solved.burden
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
    let mut inputs = Input::all(&brief, &models, &[solved.entry.concept]);
    let is_in = |names: &[&str], input: &Input| names.contains(&input.name.as_str());
    inputs.retain(|input| is_in(&HEAVIER, input) || is_in(&LIGHTER, input));
    assert_eq!(inputs.len(), HEAVIER.len() + LIGHTER.len());
    let changes = in_parallel(&inputs, |input| {
        solved.changes(input, &brief, &models).unwrap()
    });
    for (input, [at_low, at_high]) in inputs.iter().zip(changes) {
        println!("{:28} {at_low:+.4} kg, {at_high:+.4} kg", input.name);
        let (lighter, heavier) = if is_in(&HEAVIER, input) {
            (at_low, at_high)
        } else {
            (at_high, at_low)
        };
        assert!(lighter < -1e-4 && heavier > 1e-4);
    }
}

/// The uncertainty of an airfoil or a propeller is not shared between different ones.
#[test]
fn separate_errors_move_only_the_concepts_with_that_part() {
    let concepts = [Lift::Plain, Lift::Flapped].map(|lift| entry("", lift, Motors::One).concept);
    let labels: Vec<_> = Input::all(&brief(), &models(), &concepts)
        .iter()
        .map(Input::label)
        .collect();
    let labels_of = |name: &str| -> Vec<_> {
        labels
            .iter()
            .filter(|label| label.starts_with(name))
            .collect()
    };
    assert_eq!(
        labels_of("max_lift.section"),
        [
            "max_lift.section of plain wings",
            "max_lift.section of wings with flaps"
        ]
    );
    assert_eq!(
        labels_of("propeller.torque"),
        ["propeller.torque of one motor"]
    );
    assert_eq!(labels_of("fittings.share"), ["fittings.share"]);
}

/// The climb takes all but 0.1 s of the hour, so a slower climb is not a valid mission.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_mission_at_the_edge_still_has_sensitivities() {
    let mut brief = brief();
    brief.mission.climb_rate = 0.1;
    brief.mission.climb_height = 359.99;
    brief.mission.battery_reserve = 0.1;
    let models = models();
    let solved = solve(&brief, &models, entry("plain", Lift::Plain, Motors::One));
    let list = solved.sensitivities(&brief, &models);
    assert!(list.iter().any(|own| own.name == "time limit"));
}

impl Solved {
    fn sensitivities(&self, brief: &Brief, models: &Models) -> Vec<Sensitivity> {
        sensitivities(brief, self.entry.concept, models, &self.aircraft)
            .unwrap()
            .expect("the burden changes smoothly")
    }
}

fn solve(brief: &Brief, models: &Models, entry: Entry) -> Solved {
    let problem = Problem::new(brief, entry.concept, models).unwrap();
    let Found::Best(x) = problem.search(4).unwrap() else {
        panic!("no aircraft");
    };
    let aircraft = problem.aircraft(&x).unwrap();
    Solved {
        burden: aircraft.burden(),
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

/// Every sensitivity to the brief, for the lightest and the most different concept, against sizing again
/// with the number a little lower and higher.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn sensitivities_match_sizing_again() {
    // The climb rate costs so little that a search that stops a milligram early would hide
    // it at a smaller step. A larger one takes parts of the spar off their thinnest gauge.
    const STEP: f64 = 5e-3;
    let (brief, models) = (brief(), models());
    let mut wrong = Vec::new();
    for concept in [
        entry("plain", Lift::Plain, Motors::One),
        Entry {
            name: "flaps, two motors, V tail".to_owned(),
            concept: Concept {
                lift: Lift::Flapped,
                motors: Motors::Two,
                tail: TailShape::Vee,
            },
        },
    ] {
        let solved = solve(&brief, &models, concept.clone());
        let list = solved.sensitivities(&brief, &models);
        let list: Vec<_> = list
            .into_iter()
            .filter(|own| NUMBERS.iter().any(|number| number.name == own.name))
            .collect();
        let again = in_parallel(&list, |own| {
            let number = NUMBERS.iter().find(|n| n.name == own.name).unwrap();
            let mass_at = |share: f64| {
                let brief = number.set(&brief, own.value * (1.0 + share));
                let problem = Problem::new(&brief, concept.concept, &models).unwrap();
                let best = problem.search_near(&solved.x).unwrap();
                best.values.objective.exp()
            };
            (mass_at(STEP) - mass_at(-STEP)) / (2.0 * STEP * own.value)
        });
        println!("{}, {:.3} kg", concept.name, solved.burden);
        for (own, again) in list.iter().zip(again) {
            let per_percent = again * own.value * 0.01;
            println!(
                "{:26} {:>9.5} kg for 1%, again {per_percent:>9.5}",
                own.name,
                own.per_percent()
            );
            if (own.per_unit / again - 1.0).abs() > 0.01 {
                wrong.push(own.name.clone());
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:?}");
}

#[test]
fn an_input_that_grounds_only_the_lightest_leaves_a_tie() {
    const NEVER: f64 = f64::INFINITY;
    // Two aircraft of 8 kg and 7 kg, and what one input adds to each.
    let gap = |mass: f64, lightest: f64| {
        let change = relative(ratio(mass, 8.0), ratio(lightest, 7.0));
        behind(
            &Goal::Lightest,
            7.0,
            spread([[0.0, change]].into_iter(), 8.0),
        )
    };
    assert_eq!(gap(0.2, NEVER).low, -NEVER);
    assert_eq!(gap(NEVER, 0.2).low, 1.0);
    assert_eq!(gap(NEVER, 0.2).high, NEVER);
    assert_eq!((gap(NEVER, NEVER).low, gap(NEVER, NEVER).high), (1.0, 1.0));
}

#[test]
fn a_range_has_no_negative_mass_and_counts_each_input_once() {
    // Two inputs that each take off or add most of the mass.
    let wide = spread([[-2.0, 2.0]; 2].into_iter(), 10.0);
    assert!(wide.low > 0.0 && wide.high > 100.0, "{wide:?}");
    // Both ends of one input make the aircraft heavier.
    let same_way = spread([[0.1, 0.2]].into_iter(), 1.0);
    assert_eq!(same_way.low, 1.0);
    assert!((same_way.high.ln() - 0.2).abs() < 1e-12);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_mission_without_payload_mass_has_sensitivities() {
    let mut brief = brief();
    brief.mission.payload.mass = 0.0;
    let models = models();
    let solved = solve(&brief, &models, entry("plain", Lift::Plain, Motors::One));
    let list = solved.sensitivities(&brief, &models);
    assert!(list.iter().any(|own| own.name == "distance"));
}

/// Hours in the air for each kilogram, with the distance open. The slopes of a score must
/// match sizing again too, for the brief and for the models.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_score_ranks_concepts_and_has_sensitivities() {
    let mut brief = brief();
    brief.mission.time_limit = 24.0 * 3600.0;
    brief.mission.max_takeoff_mass = Some(8.0);
    let mut score = Score::new(|flown| flown.flight_time / 3600.0);
    score.distance = Some((20e3, 1000e3));
    brief.goal = Goal::Highest(score);
    let models = models();
    let entries = [
        entry("plain", Lift::Plain, Motors::One),
        entry("flaps", Lift::Flapped, Motors::One),
    ];
    let study = compare(&brief, &entries, &models, 4).unwrap();
    let [best, second] = &study.ranked[..] else {
        panic!("{:?}", study.failed);
    };
    println!(
        "{} {:?}\n{} {:?} {:?}",
        best.entry.name, best.merit, second.entry.name, second.merit, second.behind
    );
    assert!(best.merit.value > second.merit.value);
    assert!((best.merit.value - second.merit.value - second.behind.value).abs() < 1e-12);
    for estimate in [best.merit, second.merit, second.behind] {
        assert!(estimate.low < estimate.value && estimate.value < estimate.high);
    }

    let solved = solve(&brief, &models, best.entry.clone());
    let list = solved.sensitivities(&brief, &models);
    let slope = |name: &str| list.iter().find(|own| own.name == name).unwrap().per_unit;
    let score_with =
        |brief: &Brief, models: &Models| 1.0 / solved.burden_with(brief, models).unwrap();
    let limit = [7.9, 8.1].map(|limit| {
        let mut brief = brief.clone();
        brief.mission.max_takeoff_mass = Some(limit);
        score_with(&brief, &models)
    });
    let again = (limit[1] - limit[0]) / 0.2;
    let expected = slope("takeoff mass limit");
    println!("{expected:.4} h for 1 kg, again {again:.4}");
    assert!((expected / again - 1.0).abs() < 0.02);

    let inputs = Input::all(&brief, &models, &[solved.entry.concept]);
    let battery = inputs
        .iter()
        .find(|input| input.name == "battery.energy_per_mass");
    let ends = BOUNDS.map(|bound| {
        let (mut brief, mut models) = (brief.clone(), models.clone());
        let battery = battery.unwrap();
        battery.shift(bound, 0.1, &mut brief, &mut models).unwrap();
        let value = battery.property(&brief, &models).estimate.value;
        (value, score_with(&brief, &models))
    });
    let again = (ends[1].1 - ends[0].1) / (ends[1].0 - ends[0].0);
    let expected = slope("battery.energy_per_mass");
    println!("{expected:.5} h for 1 Wh/kg, again {again:.5}");
    assert!((expected / again - 1.0).abs() < 0.02);
}

/// Numbers for an aircraft with one airfoil say nothing about the error of another airfoil.
#[test]
fn a_check_of_one_airfoil_leaves_the_doubt_about_another() {
    let (brief, models) = (brief(), models());
    let [plain, flaps] = [Lift::Plain, Lift::Flapped].map(|lift| Concept {
        lift,
        ..Concept::default()
    });
    let design = Unknowns::of(&brief, Lift::Flapped)
        .map(|variable| 0.5 * (variable.usual.0 + variable.usual.1));
    let lift = |brief: &Brief, models: &Models, concept| {
        let aircraft = evaluate(brief, concept, models, &design).unwrap();
        aircraft.performance.stall.lift()
    };
    let mut checked = brief.clone();
    let better = BetterNumber {
        quantity: Quantity::StallLift,
        value: lift(&brief, &models, plain),
        source: SourceId("a wind tunnel".to_owned()),
    };
    checked.correct(plain, &design, vec![better]);
    let moved = |brief: &Brief, of: Concept, label: &str| {
        let inputs = Input::all(brief, &models, &[plain, flaps]);
        let input = inputs.iter().find(|input| input.label() == label).unwrap();
        let (mut brief, mut models) = (brief.clone(), models.clone());
        let before = lift(&brief, &models, of);
        input
            .shift(Bound::High, 1.0, &mut brief, &mut models)
            .unwrap();
        lift(&brief, &models, of) / before - 1.0
    };
    let of_plain = "max_lift.section of plain wings";
    let of_flaps = "max_lift.section of wings with flaps";
    assert!(moved(&checked, plain, of_plain).abs() < 1e-9);
    let doubt = moved(&checked, flaps, of_flaps);
    assert!(doubt > 0.01);
    assert!((doubt - moved(&brief, flaps, of_flaps)).abs() < 1e-9);
}
