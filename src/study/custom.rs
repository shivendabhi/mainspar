//! Makes small changes to an airfoil, and says whether they are worth it.

use std::f64::consts::PI;
use std::sync::Arc;

use serde::Serialize;

use super::airfoils::{Verdict, burden_on_trial, judge, on_trial};
use crate::aero::{Airfoil, Trial};
use crate::design::Concept;
use crate::optimize::{Values, minimize};
use crate::parallel::in_parallel;
use crate::sizing::{Aircraft, Brief, Models, Problem, SizingError, Unknowns};

/// As [`Airfoil::reshaped`] takes them.
type Changes = [f64; 8];

const AVERAGED: Trial = Trial {
    averaged: true,
    ..Trial::NONE
};

/// Farthest that a point of the outline moves, divided by chord.
const FARTHEST: f64 = 0.005;

/// A new shape close to an airfoil, and the case against it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CustomAirfoil {
    /// The new shape. It has no more greatest lift than the start.
    pub airfoil: Arc<Airfoil>,
    pub aircraft: Aircraft,
    /// The takeoff mass or the score.
    pub merit: f64,
    /// The merit of the start, sized in the same way.
    pub start_merit: f64,
    /// The merit with all the greatest lift that the model predicts for the new shape, which
    /// nobody has tested. `None` when the model is not sure.
    pub merit_with_predicted_lift: Option<f64>,
    /// Why the start is the better choice. Empty when the new shape is worth it.
    pub against: Vec<String>,
}

/// Looks for the best aircraft with small and smooth changes to the airfoil of the brief.
///
/// The drag of an airfoil is the mean of four points around each flight condition here, so the
/// merits differ a little from those of [`airfoils`](super::airfoils). `rivals` are other
/// airfoils that the new shape has to beat. The generic airfoil is always one of them.
pub fn custom_airfoil(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    rivals: &[Arc<Airfoil>],
    starts: usize,
) -> Result<CustomAirfoil, SizingError> {
    let (mean_brief, mean_models) = on_trial(brief, models, AVERAGED)?;
    let with = |airfoil: &Arc<Airfoil>| Brief {
        airfoil: airfoil.clone(),
        ..mean_brief.clone()
    };
    let solve = |airfoil| judge(&with(airfoil), concept, &mean_models, starts);
    let start = &brief.airfoil;
    let refuse = |reason: &str| Err(SizingError::NoCustomAirfoil(reason.to_owned()));
    if start.proportions().is_none() {
        return refuse("sizing chooses its shape already");
    }
    let first = match solve(start)? {
        Verdict::Flies(first) => first,
        Verdict::NotJudged(reason) => return refuse(&reason),
        Verdict::Fails(_) => return refuse("no aircraft with it flies the mission"),
    };
    let reshaped = |changes: &Changes| -> Option<Arc<Airfoil>> {
        let name = format!("{} changed", start.name());
        let own = start.reshaped(&name, changes)?.ok()?;
        Some(Arc::new(own.with_lift_limit(start.clone())?))
    };
    let size_near = |airfoil: &Arc<Airfoil>| -> Option<Aircraft> {
        let brief = with(airfoil);
        let problem = Problem::new(&brief, concept, &mean_models).ok()?;
        problem.aircraft(&problem.follow(&first.x)?.x).ok()
    };
    let covered = Unknowns::of(brief, concept.lift);
    let covered = [covered.wing_camber.range, covered.wing_thickness.range];
    let changes = search(start, covered, |changes| {
        Some(size_near(&reshaped(changes)?)?.burden())
    });
    let (airfoil, aircraft) = changes
        .and_then(|changes| {
            let airfoil = reshaped(&changes)?;
            Some((airfoil.clone(), size_near(&airfoil)?))
        })
        .unwrap_or_else(|| (start.clone(), first.aircraft.clone()));

    let burden = aircraft.burden();
    let on = |airfoil: &Arc<Airfoil>, trial| burden_on_trial(&first, &with(airfoil), models, trial);
    let mut against = doubts(
        start,
        &airfoil,
        1.0 - burden / first.burden,
        |airfoil, trial| Ok(on(airfoil, trial)? / first.burden),
    )?;
    for rival in [&Airfoil::generic()].into_iter().chain(rivals) {
        match solve(rival)? {
            Verdict::Flies(own) if own.burden <= burden => {
                against.push(format!("`{}` is at least as good", rival.name()));
            }
            Verdict::NotJudged(reason) => {
                against.push(format!("`{}` may be better: {reason}", rival.name()));
            }
            Verdict::Flies(_) | Verdict::Fails(_) => {}
        }
    }
    let unlimited = Arc::new(Airfoil::clone(&airfoil).without_lift_limit());
    let predicted = on(&unlimited, AVERAGED)?;
    let merit = |burden| brief.goal.convert(burden);
    Ok(CustomAirfoil {
        airfoil,
        aircraft,
        merit: merit(burden),
        start_merit: merit(first.burden),
        merit_with_predicted_lift: predicted.is_finite().then(|| merit(predicted)),
        against,
    })
}

/// What speaks against the changed airfoil next to its start. `gain` is the share of the burden
/// that it saves. `growth` gives the burden with an airfoil on a trial, divided by that of the
/// start.
fn doubts(
    start: &Arc<Airfoil>,
    changed: &Arc<Airfoil>,
    gain: f64,
    growth: impl Fn(&Arc<Airfoil>, Trial) -> Result<f64, SizingError>,
) -> Result<Vec<String>, SizingError> {
    /// The new shape has to gain more than this much airfoil drag costs.
    const DRAG_ERROR: f64 = 0.15;
    let more_drag = Trial {
        drag: 1.0 + DRAG_ERROR,
        ..AVERAGED
    };
    let rough = Trial {
        turbulent_from: 0.05,
        ..AVERAGED
    };
    let mut doubts = Vec::new();
    let needed = growth(start, more_drag)? - 1.0;
    if gain <= needed {
        doubts.push(format!(
            "it gains {:.1}%, and {:.0}% of the airfoil drag is worth {:.1}%",
            100.0 * gain,
            100.0 * DRAG_ERROR,
            100.0 * needed
        ));
    }
    let changed_rough = growth(changed, rough)?;
    if changed_rough.is_infinite() || changed_rough >= growth(start, rough)? {
        doubts.push("it does not gain with a rough surface".to_owned());
    }
    let mut waves = waves(changed).into_iter().zip(waves(start));
    if waves.any(|(changed, start)| changed > start) {
        doubts.push("its outline has more waves".to_owned());
    }
    Ok(doubts)
}

/// The changes with the least burden inside the [`limits`].
fn search(
    start: &Airfoil,
    covered: [(f64, f64); 2],
    burden: impl Fn(&Changes) -> Option<f64> + Sync,
) -> Option<Changes> {
    const EVALUATIONS: usize = 25;
    /// The search works with changes that are this much larger, so that one is large.
    const SCALE: f64 = 0.1;
    const STEP: f64 = 0.02;
    const WIDEST: f64 = 1.0;
    let unscaled = |x: Changes| x.map(|x| x * SCALE);
    let values = |x: &[f64]| {
        let x: Changes = x.try_into().ok()?;
        let beside = |index: usize, step: f64| {
            let mut near = x;
            near[index] += step;
            unscaled(near)
        };
        let mut points = vec![unscaled(x)];
        points.extend((0..x.len()).flat_map(|i| [beside(i, -STEP), beside(i, STEP)]));
        let burdens = in_parallel(&points, |changes| Some(burden(changes)?.ln()));
        let here = burdens[0]?;
        let limits: Vec<_> = points
            .iter()
            .map(|changes| limits(start, covered, changes))
            .collect::<Option<_>>()?;
        // A neighbour outside the models has no burden.
        let slope = |i: usize| match (burdens[2 * i + 1], burdens[2 * i + 2]) {
            (Some(low), Some(high)) => (high - low) / (2.0 * STEP),
            (Some(low), None) => (here - low) / STEP,
            (None, Some(high)) => (high - here) / STEP,
            (None, None) => 0.0,
        };
        let limit_slope = |limit: usize, i: usize| {
            (limits[2 * i + 2][limit] - limits[2 * i + 1][limit]) / (2.0 * STEP)
        };
        Some(Values {
            objective: here,
            objective_gradient: (0..x.len()).map(slope).collect(),
            constraint_gradients: (0..limits[0].len())
                .map(|limit| (0..x.len()).map(|i| limit_slope(limit, i)).collect())
                .collect(),
            constraints: limits[0].clone(),
        })
    };
    let start = Changes::default();
    let found = minimize(
        values,
        &start,
        &start.map(|_| (-WIDEST, WIDEST)),
        EVALUATIONS,
    )?;
    Some(unscaled(found.x.try_into().ok()?))
}

/// How far the changed airfoil is past each limit on its shape. Zero or less is inside. `covered`
/// has the camber and thickness that the models cover, and the start may lie just outside.
fn limits(start: &Airfoil, covered: [(f64, f64); 2], changes: &Changes) -> Option<Vec<f64>> {
    const MOST_MOMENT_GROWTH: f64 = 0.1;
    /// The moment of an airfoil with less than this can grow by the same amount as this one.
    const SMALL_MOMENT: f64 = 0.02;
    const LEAST_REAR_THICKNESS: f64 = 0.9;
    const PLACES: u32 = 25;
    let own = start.reshaped("", changes)?.ok()?;
    let moment =
        |airfoil: &Airfoil| Some((airfoil.proportions()?[0] * airfoil.moment_per_camber).abs());
    let (from, to) = (moment(start)?, moment(&own)?);
    let rear = |airfoil| {
        let [upper, lower] = sides(airfoil, 0.95);
        upper - lower
    };
    let mut all = vec![
        (to - from) / from.max(SMALL_MOMENT) - MOST_MOMENT_GROWTH,
        LEAST_REAR_THICKNESS - rear(&own) / rear(start),
    ];
    let proportions = start.proportions()?.into_iter().zip(own.proportions()?);
    for ((from, to), (low, high)) in proportions.zip(covered) {
        all.extend([low.min(from) / to - 1.0, to / high.max(from) - 1.0]);
    }
    for place in 0..PLACES {
        let x = 0.5 * (1.0 - (PI * (f64::from(place) + 0.5) / f64::from(PLACES)).cos());
        let (from, to) = (sides(start, x), sides(&own, x));
        for (from, to) in from.into_iter().zip(to) {
            let moved = (to - from) / FARTHEST;
            all.extend([moved - 1.0, -moved - 1.0]);
        }
    }
    // A side that bends one way around a place keeps bending that way.
    for place in 1..20 {
        let x = f64::from(place) / 20.0;
        let [before, here, after] = [x - 0.04, x, x + 0.04].map(|x| bends(start, x));
        for side in 0..2 {
            let sign = here[side].signum();
            if before[side] * sign > 0.0 && after[side] * sign > 0.0 {
                all.push(-bends(&own, x)[side] * sign);
            }
        }
    }
    Some(all)
}

/// Heights of both sides of an airfoil with a shape of its own.
fn sides(airfoil: &Airfoil, x: f64) -> [f64; 2] {
    let [camber, thickness_ratio] = airfoil.proportions().expect("a shape of its own");
    airfoil.sides(x, camber, thickness_ratio)
}

/// Second derivative of both sides.
fn bends(airfoil: &Airfoil, x: f64) -> [f64; 2] {
    const STEP: f64 = 0.009;
    let [before, here, after] = [x - STEP, x, x + STEP].map(|x| sides(airfoil, x));
    [0, 1].map(|side| (before[side] - 2.0 * here[side] + after[side]) / STEP.powi(2))
}

/// How often each side changes the way that it bends.
fn waves(airfoil: &Airfoil) -> [usize; 2] {
    /// Flatter than this is straight.
    const STRAIGHT: f64 = 0.03;
    let bends: Vec<_> = (3..=97)
        .map(|i| bends(airfoil, f64::from(i) / 100.0))
        .collect();
    [0, 1].map(|side| {
        let bent = bends.iter().map(|bends| bends[side]);
        let bent: Vec<_> = bent.filter(|bend| bend.abs() > STRAIGHT).collect();
        bent.windows(2)
            .filter(|pair| pair[0] * pair[1] < 0.0)
            .count()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fixtures::outline;

    /// Each limit has a change that breaks it. The numbers are changes of the camber line at
    /// four places from the front to the rear, and then of half the thickness.
    #[test]
    fn a_change_can_break_each_limit() {
        let points = outline(40, 0.1, |x| 0.12 * x * (1.0 - x));
        let start = Airfoil::from_outline("start", &points).unwrap();
        let [camber, thickness] = start.proportions().unwrap();
        let wide = [(0.0, 1.0); 2];
        let broken = |covered, changes: [f64; 8]| -> Vec<usize> {
            let limits = limits(&start, covered, &changes).unwrap();
            let past = limits
                .iter()
                .enumerate()
                .filter(|(_, limit)| **limit > 1e-9);
            // The moment, the rear thickness, four for the range, 100 for the outline, and bends.
            let kinds = past.map(|(i, _)| match i {
                0 | 1 => i,
                2..6 => 2,
                6..106 => 3,
                _ => 4,
            });
            let mut kinds: Vec<_> = kinds.collect();
            kinds.dedup();
            kinds
        };
        let one = |index: usize, change: f64| {
            let mut changes = [0.0; 8];
            changes[index] = change;
            changes
        };
        assert_eq!(broken(wide, [0.0; 8]), []);
        assert!(broken(wide, one(3, 0.02)).contains(&0));
        assert!(broken(wide, one(7, -0.02)).contains(&1));
        assert!(broken([(0.0, camber), wide[1]], one(1, 0.005)).contains(&2));
        assert!(broken([wide[0], (thickness, 1.0)], one(5, -0.005)).contains(&2));
        assert!(broken(wide, one(1, 0.05)).contains(&3));
        assert!(broken(wide, one(7, 0.1)).contains(&4));
    }
}
