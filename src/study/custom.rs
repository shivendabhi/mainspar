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
    /// The new shape has to gain more than this much airfoil drag costs.
    const DRAG_ERROR: f64 = 0.15;
    let averaged = Trial {
        averaged: true,
        ..Trial::default()
    };
    let (mean_brief, mean_models) = on_trial(brief, models, averaged)?;
    let with = |airfoil: &Arc<Airfoil>| Brief {
        airfoil: airfoil.clone(),
        ..mean_brief.clone()
    };
    let solve = |airfoil| judge(&with(airfoil), concept, &mean_models, starts);
    let start = &brief.airfoil;
    if start.proportions().is_none() {
        let reason = "sizing chooses its shape already".to_owned();
        return Err(SizingError::NoCustomAirfoil(reason));
    }
    let first = match solve(start)? {
        Verdict::Flies(first) => first,
        Verdict::NotJudged(reason) => return Err(SizingError::NoCustomAirfoil(reason)),
        Verdict::Fails(_) => {
            let reason = "no aircraft with it flies the mission".to_owned();
            return Err(SizingError::NoCustomAirfoil(reason));
        }
    };
    let reshaped = |changes: &[f64]| -> Option<Arc<Airfoil>> {
        let name = format!("{} changed", start.name());
        let own = start.reshaped(&name, changes.try_into().ok()?)?.ok()?;
        Some(Arc::new(own.with_lift_limit(start.clone())))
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
    let on = |airfoil, trial| burden_on_trial(&first, &with(airfoil), models, trial);
    let mut against = Vec::new();
    let more_drag = Trial {
        drag: 1.0 + DRAG_ERROR,
        ..averaged
    };
    let needed = on(start, more_drag)? / first.burden - 1.0;
    let gain = 1.0 - burden / first.burden;
    if gain <= needed {
        against.push(format!(
            "it gains {:.1}%, and 15% of the airfoil drag is worth {:.1}%",
            100.0 * gain,
            100.0 * needed
        ));
    }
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
    let rough = Trial {
        turbulent_from: 0.05,
        ..averaged
    };
    let (own_rough, start_rough) = (on(&airfoil, rough)?, on(start, rough)?);
    if own_rough.is_infinite() || own_rough >= start_rough {
        against.push("it does not gain with a rough surface".to_owned());
    }
    if waves(&airfoil)
        .iter()
        .zip(waves(start))
        .any(|(own, start)| *own > start)
    {
        against.push("its outline has more waves".to_owned());
    }
    let unlimited = Arc::new(Airfoil::clone(&airfoil).without_lift_limit());
    let predicted = on(&unlimited, averaged)?;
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

/// The changes with the least burden inside the [`limits`].
fn search(
    start: &Airfoil,
    covered: [(f64, f64); 2],
    burden: impl Fn(&[f64]) -> Option<f64> + Sync,
) -> Option<Vec<f64>> {
    const EVALUATIONS: usize = 25;
    /// The search works with changes that are this much larger, so that one is large.
    const SCALE: f64 = 0.1;
    const STEP: f64 = 0.02;
    const WIDEST: f64 = 1.0;
    let unscaled = |x: &[f64]| x.iter().map(|x| x * SCALE).collect::<Vec<_>>();
    let values = |x: &[f64]| {
        let beside = |index: usize, step: f64| {
            let mut near = x.to_vec();
            near[index] += step;
            unscaled(&near)
        };
        let mut points = vec![unscaled(x)];
        points.extend((0..8).flat_map(|i| [beside(i, -STEP), beside(i, STEP)]));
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
            objective_gradient: (0..8).map(slope).collect(),
            constraint_gradients: (0..limits[0].len())
                .map(|limit| (0..8).map(|i| limit_slope(limit, i)).collect())
                .collect(),
            constraints: limits[0].clone(),
        })
    };
    let found = minimize(values, &[0.0; 8], &[(-WIDEST, WIDEST); 8], EVALUATIONS)?;
    Some(unscaled(&found.x))
}

/// How far the changed airfoil is past each limit on its shape. Zero or less is inside. `covered`
/// has the camber and thickness that the models cover, and the start may lie just outside.
fn limits(start: &Airfoil, covered: [(f64, f64); 2], changes: &[f64]) -> Option<Vec<f64>> {
    const MOST_MOMENT_GROWTH: f64 = 0.1;
    /// The moment of an airfoil with less than this can grow by the same amount as this one.
    const SMALL_MOMENT: f64 = 0.02;
    const LEAST_REAR_THICKNESS: f64 = 0.9;
    const PLACES: u32 = 25;
    let own = start.reshaped("", changes.try_into().ok()?)?.ok()?;
    let moment =
        |airfoil: &Airfoil| Some((airfoil.proportions()?[0] * airfoil.moment_per_camber).abs());
    let (from, to) = (moment(start)?, moment(&own)?);
    let rear = |airfoil| sides(airfoil, 0.95).map(|[upper, lower]| upper - lower);
    let mut all = vec![
        (to - from) / from.max(SMALL_MOMENT) - MOST_MOMENT_GROWTH,
        LEAST_REAR_THICKNESS - rear(&own)? / rear(start)?,
    ];
    let proportions = start.proportions()?.into_iter().zip(own.proportions()?);
    for ((from, to), (low, high)) in proportions.zip(covered) {
        all.extend([low.min(from) / to - 1.0, to / high.max(from) - 1.0]);
    }
    for place in 0..PLACES {
        let x = 0.5 * (1.0 - (PI * (f64::from(place) + 0.5) / f64::from(PLACES)).cos());
        let (from, to) = (sides(start, x)?, sides(&own, x)?);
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
fn sides(airfoil: &Airfoil, x: f64) -> Option<[f64; 2]> {
    let [camber, thickness_ratio] = airfoil.proportions()?;
    Some(airfoil.sides(x, camber, thickness_ratio))
}

/// Second derivative of both sides.
fn bends(airfoil: &Airfoil, x: f64) -> [f64; 2] {
    const STEP: f64 = 0.009;
    let [before, here, after] =
        [x - STEP, x, x + STEP].map(|x| sides(airfoil, x).unwrap_or_default());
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

    /// Each limit has a change that breaks it. The numbers are changes of the camber line at
    /// four places from the front to the rear, and then of half the thickness.
    #[test]
    fn a_change_can_break_each_limit() {
        let x = |i: i32| 0.5 * (1.0 - (f64::from(i) * PI / 40.0).cos());
        let points: Vec<_> = (-40..=40)
            .map(|i| {
                let half = 0.1 * Airfoil::generic().sides(x(i), 0.0, 1.0)[0];
                let side = if i <= 0 { half } else { -half };
                [x(i), 0.12 * x(i) * (1.0 - x(i)) + side]
            })
            .collect();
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
