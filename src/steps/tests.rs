//! Checks of the steps. Run them with `cargo test --release`.

use super::*;
use crate::fixtures::{brief, models};
use crate::goal::{Goal, Score};

fn poor_guesses() -> [Guesses; 2] {
    [
        Guesses {
            aspect_ratio: 6.0,
            lift_to_drag: 8.0,
            wing_taper: 1.0,
            ..Guesses::default()
        },
        Guesses {
            aspect_ratio: 16.0,
            lift_to_drag: 18.0,
            zero_lift_drag: 0.02,
            wing_thickness: 0.15,
            wing_camber: 0.045,
            ..Guesses::default()
        },
    ]
}

/// One dimension at a time has to lead to the aircraft that the optimizer finds with all of
/// them at once, wherever it starts.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_steps_arrive_at_the_best_aircraft_from_different_guesses() {
    let mut slow = brief();
    slow.mission.time_limit = 4.0 * 3600.0;
    let models = models();
    let [narrow, wide] = poor_guesses();
    for (brief, guesses) in [
        (brief(), Guesses::default()),
        (brief(), narrow),
        (brief(), wide),
        (slow, narrow),
    ] {
        let steps = walk(&brief, Concept::default(), &models, &guesses, 8).unwrap();
        let Some(Outcome::Solved(first)) = &steps.first else {
            panic!("no first aircraft: {:?}", steps.first);
        };
        let gap = steps.gap().unwrap();
        println!("from {:.2} kg, gap {gap:.5}", first.masses.total());
        assert!(first.masses.total() > 1.05 * steps.last().unwrap().masses.total());
        assert!(gap.abs() < 0.01);
    }
}

/// The steps leave the span alone, and no decision makes the aircraft heavier.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_dimension_that_the_brief_fixes_is_not_decided() {
    let mut brief = brief();
    brief.fixed.wing_span = Some(2.0);
    let steps = walk(
        &brief,
        Concept::default(),
        &models(),
        &Guesses::default(),
        4,
    )
    .unwrap();
    assert!(steps.decisions.iter().all(|step| step.name != "wing_span"));
    assert_eq!(steps.last().unwrap().unknowns.wing_span, 2.0);
    let masses: Vec<f64> = steps
        .decisions
        .iter()
        .map(|decision| decision.aircraft().unwrap().masses.total())
        .collect();
    assert!(masses.windows(2).all(|pair| pair[1] <= pair[0]));
    assert!(steps.gap().unwrap().abs() < 0.01);
    // The steps hold the camber, and it still counts as being at the edge of the models.
    let last = steps.last().unwrap();
    assert!(last.at_model_limit.contains(&"wing_camber"));
}

/// The range equation worked out by hand for 2 kg over 100 km in an hour.
#[test]
fn the_first_sketch_matches_a_hand_calculation() {
    let (brief, models) = (brief(), models());
    let (closure, _) = Guesses::default().sketches(&brief, &models);
    // 250 Wh/kg with 20% left, and 32.8 m/s through the air for an hour.
    let usable = 250.0 * 3600.0 * 0.8;
    let air_distance = (100e3 / 3600.0 + 5.0) * 3600.0;
    let share = 9.80665 * (air_distance / 12.0 + 120.0) / (0.6 * usable);
    let avionics = 10.0 * 3600.0 / usable;
    let mass = (2.0 + 0.35 + avionics) / (1.0 - 0.35 - share);
    assert!((closure.takeoff_mass.unwrap() / mass - 1.0).abs() < 1e-12);
    assert!((closure.battery_share - (share + avionics / mass)).abs() < 1e-12);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_mission_that_no_sketch_closes_ends_the_steps() {
    let mut brief = brief();
    brief.mission.distance = 600e3;
    brief.mission.time_limit = 5.0 * 3600.0;
    let steps = walk(
        &brief,
        Concept::default(),
        &models(),
        &Guesses::default(),
        1,
    )
    .unwrap();
    assert_eq!(steps.closure.takeoff_mass, None);
    assert_eq!(steps.first, None);
    assert!(steps.last().is_none() && steps.gap().is_none());
}

/// The first shape keeps to the span limit, and a score that opens the distance does not use
/// the one in the mission.
#[test]
fn the_sketches_keep_to_the_brief() {
    let models = models();
    let guesses = Guesses::default();
    let mut narrow = brief();
    narrow.mission.max_wing_span = Some(1.5);
    let (_, sketches) = guesses.sketches(&narrow, &models);
    let shape = guesses.first_shape(&narrow, &sketches).unwrap();
    assert_eq!(shape.wing_span, Some(1.5));

    let mut score = Score::new(|flown| flown.distance);
    score.distance = Some((50e3, 200e3));
    let mut open = Brief {
        goal: Goal::Highest(score),
        ..brief()
    };
    let (closure, _) = guesses.sketches(&open, &models);
    open.mission.distance = 1.0;
    assert_eq!(guesses.sketches(&open, &models).0, closure);
}

#[test]
fn impossible_guesses_are_errors() {
    let guesses = Guesses {
        efficiency: -1.0,
        ..Guesses::default()
    };
    let error = walk(&brief(), Concept::default(), &models(), &guesses, 1).unwrap_err();
    assert!(error.to_string().contains("guesses above zero"), "{error}");
}
