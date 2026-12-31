//! Finds the best aircraft of one concept that flies a mission.

// Start with `problem.rs`. It takes a set of unknowns through lift, drag, power, energy, and
// mass, in the order in which an engineer works them out. `requirements.rs` lists what the
// aircraft must then meet, and `search.rs` looks for the best one that does.

mod aircraft;
mod brief;
mod geometry;
mod problem;
mod requirements;
mod search;
mod unknowns;
mod weighing;

use thiserror::Error;

pub(crate) use geometry::{AVIONICS_LENGTH, motor_size};
pub(crate) use requirements::battery_length;

pub use aircraft::{Aircraft, Outcome, Performance};
pub use brief::{Avionics, Brief};
pub(crate) use problem::Problem;
pub use requirements::{Kind, Measure, Requirement};
pub(crate) use search::Found;
pub use unknowns::{NAMES, Unknowns};

use crate::aero::{AeroError, Aerodynamics};
use crate::corrections::CorrectionError;
use crate::design::Concept;
use crate::material::PropertyError;
use crate::mission::BriefError;
use crate::power::{PowerError, PowerModel};

#[derive(Debug, Clone, PartialEq, Error)]
pub enum SizingError {
    #[error(transparent)]
    Aero(#[from] AeroError),
    #[error(transparent)]
    Power(#[from] PowerError),
    #[error(transparent)]
    Property(#[from] PropertyError),
    #[error(transparent)]
    Brief(#[from] BriefError),
    #[error(transparent)]
    Correction(#[from] CorrectionError),
    #[error("this airfoil cannot be changed, because {0}")]
    NoCustomAirfoil(String),
    #[error("`{name}` can be from {low} to {high}, and not {}", (value * 1e4).round() / 1e4)]
    FixedOutOfRange {
        name: &'static str,
        value: f64,
        low: f64,
        high: f64,
    },
    #[error("a design cannot have a `{name}` of {value}")]
    NotADesign { name: &'static str, value: f64 },
    #[error("the score of an aircraft must be a number above zero")]
    Score,
    #[error("the wing makes no lift in cruise")]
    NoLift,
    #[error("no starting point has a value. The last one failed because {0}")]
    NoStart(Box<SizingError>),
}

/// The models that every sizing shares. Making them takes much longer than using them, so
/// make them once.
#[derive(Debug, Clone)]
pub struct Models {
    pub aerodynamics: Aerodynamics,
    pub power: PowerModel,
}

/// Solves from `starts` different points, at least one, and keeps the best aircraft.
///
/// The outcome is the same every time. When no aircraft works, it tells which demands of
/// the mission stand in the way, and by how much.
pub fn size(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
) -> Result<Outcome, SizingError> {
    Problem::new(brief, concept, models)?.size(starts)
}

/// Sizes one aircraft for each brief, such as briefs with a longer and longer wing.
///
/// Each search starts from the aircraft before it, which is faster than [`size`]. So put
/// the briefs in an order in which the aircraft changes little by little.
pub fn sweep(
    briefs: &[Brief],
    concept: Concept,
    models: &Models,
    starts: usize,
) -> Result<Vec<Outcome>, SizingError> {
    let mut last: Option<Unknowns<f64>> = None;
    briefs
        .iter()
        .map(|brief| {
            let problem = Problem::new(brief, concept, models)?;
            let near = last.and_then(|last| problem.search_near(&problem.nearest(&last)));
            let outcome = match near {
                Some(best) => Outcome::Solved(Box::new(problem.aircraft(&best.x)?)),
                None => problem.size(starts)?,
            };
            if let Outcome::Solved(aircraft) = &outcome {
                last = Some(aircraft.unknowns);
            }
            Ok(outcome)
        })
        .collect()
}

/// Works one aircraft through the mission as it is, and changes none of its dimensions. Its
/// requirements tell what it misses.
///
/// It carries the payload of the mission over the distance of the mission. Where a score
/// leaves one of them open, it keeps its own. An airfoil of the brief that is not generic sets
/// the camber and the thickness of the wing.
pub fn evaluate(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    unknowns: &Unknowns<f64>,
) -> Result<Aircraft, SizingError> {
    let problem = Problem::new(brief, concept, models)?;
    let (mut unknowns, set) = (*unknowns, brief.set());
    for name in NAMES {
        unknowns[name] = set[name].unwrap_or(unknowns[name]);
    }
    problem.check(&unknowns)?;
    problem.evaluate(&unknowns)
}

#[cfg(test)]
mod body_strength;
#[cfg(test)]
mod tests;
