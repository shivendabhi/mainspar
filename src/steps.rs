//! Arrives at an aircraft one decision at a time.
//!
//! [`walk`] starts from guesses and the range equation. Then it replaces each guess by
//! something calculated, and settles one dimension after another:
//!
//! 1. The range equation, with guesses for lift over drag, efficiency, and empty mass, tells
//!    whether the mission can close at all.
//! 2. A drag estimate chooses the airspeed. The stall speed then sets the wing area.
//! 3. The models work out the first whole aircraft, part by part. Its drag, losses, and
//!    masses replace the guesses.
//! 4. Each dimension in [`DECIDED`] is tried at several values. At each value the rest of the
//!    aircraft is sized again to meet the requirements, and the best aircraft stays.
//!    This goes around, with values closer together, until it changes nothing.
//! 5. The optimizer solves everything together, as a check on the steps.
//!
//! The steps leave a number that [`Brief::fixed`] or the airfoil sets as it is, so you can
//! overrule any of them.

mod sketch;

use crate::design::Concept;
use crate::parallel::try_in_parallel;
use crate::sizing::{Aircraft, Brief, Models, Outcome, Problem, SizingError, Unknowns, size};
use serde::Serialize;

pub use sketch::{Guesses, Sketch};

/// What the steps settle, in this order. The requirements and the goal
/// set the rest at each step, such as the wing chord, the propeller, the motor, and the
/// battery.
pub const DECIDED: [&str; 7] = [
    "wing_span",
    "airspeed",
    "wing_thickness",
    "wing_skin",
    "wing_camber",
    "wing_taper",
    "tail_arm",
];

/// How an aircraft came about.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Steps {
    /// The range equation with nothing but guesses.
    pub closure: Sketch,
    /// The range equation with a drag estimate, at each airspeed that was tried.
    pub airspeeds: Vec<Sketch>,
    /// The first aircraft that the models worked out, at the lightest of `airspeeds`. It is
    /// `None` when none of them closes, and the steps end there. They also end when no
    /// aircraft of this first shape flies. Then start again from other guesses.
    pub first: Option<Outcome>,
    pub decisions: Vec<Decision>,
    /// What the optimizer finds when it solves everything together.
    pub together: Outcome,
}

/// One dimension, tried at several values around the one before it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Decision {
    /// One of [`DECIDED`].
    pub name: &'static str,
    /// From the smallest value to the largest.
    pub trials: Vec<Trial>,
    /// Place of the best aircraft in `trials`.
    pub chosen: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Trial {
    pub value: f64,
    /// The aircraft sized around this value. It is `None` where the search found none that
    /// meets every requirement.
    pub aircraft: Option<Aircraft>,
}

impl Steps {
    /// The aircraft that the steps arrive at.
    pub fn last(&self) -> Option<&Aircraft> {
        match (self.decisions.last(), &self.first) {
            (Some(decision), _) => decision.aircraft(),
            (None, Some(Outcome::Solved(first))) => Some(first),
            (None, _) => None,
        }
    }

    /// How much heavier the last aircraft is than the one from solving everything together,
    /// as a share. With a score, how much higher the score from solving everything together
    /// is than the last one. It is `None` when either is missing.
    pub fn gap(&self) -> Option<f64> {
        match (self.last(), &self.together) {
            (Some(last), Outcome::Solved(together)) => {
                Some((last.log_burden - together.log_burden).exp() - 1.0)
            }
            _ => None,
        }
    }
}

impl Decision {
    pub fn aircraft(&self) -> Option<&Aircraft> {
        self.trials[self.chosen].aircraft.as_ref()
    }
}

/// Walks from `guesses` to an aircraft of one concept. `starts` is that of
/// [`size`].
pub fn walk(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    guesses: &Guesses,
    starts: usize,
) -> Result<Steps, SizingError> {
    guesses.check()?;
    let together = size(brief, concept, models, starts)?;
    let (closure, airspeeds) = guesses.sketches(brief, models);
    let mut steps = Steps {
        closure,
        airspeeds,
        first: None,
        decisions: vec![],
        together,
    };
    let Some(mut shape) = guesses.first_shape(brief, &steps.airspeeds) else {
        return Ok(steps);
    };
    let construction = brief.style.construction(&brief.properties)?;
    shape.wing_skin = Some(construction.wing.stock_skin());
    let mut held = brief.clone();
    let limits = Unknowns::of(brief, concept.lift);
    let given = brief.given();
    for name in DECIDED {
        if given[name].is_none() {
            let (low, high) = limits[name].range;
            held.fixed[name] = shape[name].map(|value| value.clamp(low, high));
        }
    }
    let first = size(&held, concept, models, starts)?;
    if let Outcome::Solved(aircraft) = &first {
        let open = DECIDED.into_iter().filter(|name| given[name].is_none());
        let open: Vec<_> = open.collect();
        steps.decisions = decide(held, concept, models, (**aircraft).clone(), &open)?;
    }
    steps.first = Some(first);
    Ok(steps)
}

/// Goes around the `open` dimensions until that changes nothing.
fn decide(
    mut held: Brief,
    concept: Concept,
    models: &Models,
    mut aircraft: Aircraft,
    open: &[&'static str],
) -> Result<Vec<Decision>, SizingError> {
    const ROUNDS: usize = 8;
    /// Between the values that a dimension is first tried at, as the optimizer sees them.
    /// For most dimensions this is a share, so 0.2 is about 20%.
    const FIRST_STRIDE: f64 = 0.2;
    /// Close enough that a better value in between saves no more than about 0.1%.
    const LAST_STRIDE: f64 = 0.03;
    /// A round that saves less than this share changes nothing.
    const SETTLED: f64 = 5e-4;

    let limits = Unknowns::of(&held, concept.lift);
    let mut strides = vec![FIRST_STRIDE; open.len()];
    let mut decisions = Vec::new();
    for _ in 0..ROUNDS {
        let before = aircraft.log_burden;
        for (&name, stride) in open.iter().zip(&mut strides) {
            let decision = try_around(name, *stride, &held, concept, models, &aircraft)?;
            let values = || decision.trials.iter().map(|trial| trial.value);
            let chosen = decision.trials[decision.chosen].value;
            // The next values lie closer together, unless a better one may lie further out.
            let (low, high) = limits[name].range;
            let smaller = chosen == low || values().any(|value| value < chosen);
            let larger = chosen == high || values().any(|value| value > chosen);
            if smaller && larger {
                *stride *= 0.5;
            }
            held.fixed[name] = Some(chosen);
            if let Some(chosen) = decision.aircraft() {
                aircraft = chosen.clone();
            }
            decisions.push(decision);
        }
        let saved = before - aircraft.log_burden;
        if saved < SETTLED && strides.iter().all(|stride| *stride < LAST_STRIDE) {
            break;
        }
    }
    Ok(decisions)
}

/// Sizes the aircraft again with one dimension at two smaller and two larger values.
fn try_around(
    name: &'static str,
    stride: f64,
    held: &Brief,
    concept: Concept,
    models: &Models,
    aircraft: &Aircraft,
) -> Result<Decision, SizingError> {
    let variable = Unknowns::of(held, concept.lift)[name];
    let here = aircraft.unknowns[name];
    let mut values = [-2.0, -1.0, 1.0, 2.0]
        .map(|steps| variable.unscaled(variable.scaled(here) + steps * stride))
        .map(|value| value.clamp(variable.range.0, variable.range.1))
        .to_vec();
    values.dedup();
    values.retain(|value| *value != here);
    let mut trials = try_in_parallel(&values, |&value| {
        let mut brief = held.clone();
        brief.fixed[name] = Some(value);
        let problem = Problem::new(&brief, concept, models)?;
        let near = problem.nearest(&aircraft.unknowns);
        let found = problem.follow(&near).or_else(|| problem.solve(&near));
        let aircraft = found.map(|best| problem.aircraft(&best.x)).transpose()?;
        Ok::<_, SizingError>(Trial { value, aircraft })
    })?;
    trials.push(Trial {
        value: here,
        aircraft: Some(aircraft.clone()),
    });
    trials.sort_by(|a, b| a.value.total_cmp(&b.value));
    let burden = |trial: &Trial| {
        let aircraft = trial.aircraft.as_ref();
        aircraft.map_or(f64::INFINITY, |aircraft| aircraft.log_burden)
    };
    let chosen = (0..trials.len())
        .min_by(|&a, &b| burden(&trials[a]).total_cmp(&burden(&trials[b])))
        .expect("the aircraft before is among them");
    Ok(Decision {
        name,
        trials,
        chosen,
    })
}

#[cfg(test)]
mod tests;
