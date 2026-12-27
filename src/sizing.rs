//! Finds the lightest aircraft of one concept that flies a mission.

// Start with `problem.rs`. It takes a set of unknowns through lift, drag, power, energy, and
// mass, in the order in which an engineer works them out. `requirements.rs` lists what the
// aircraft must then meet, and `search.rs` looks for the lightest one that does.

mod aircraft;
mod brief;
mod geometry;
mod problem;
mod requirements;
mod search;
mod unknowns;
mod weighing;

use thiserror::Error;

pub use aircraft::{Aircraft, Outcome, Performance};
pub use brief::{Avionics, Brief};
pub(crate) use problem::Problem;
pub use requirements::{Kind, Measure, Requirement};
pub(crate) use search::Found;

use crate::aero::{AeroError, Aerodynamics};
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

/// Solves from `starts` different points, at least one, and keeps the lightest aircraft.
///
/// The outcome is the same every time. When no aircraft works, it tells which demands of
/// the mission stand in the way, and by how much.
pub fn size(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
) -> Result<Outcome, SizingError> {
    let problem = Problem::new(brief, concept, models)?;
    Ok(match problem.search(starts)? {
        Found::Lightest(x) => Outcome::Solved(Box::new(problem.aircraft(&x)?)),
        Found::Nothing { limiting, .. } => Outcome::DoesNotClose { limiting },
    })
}

#[cfg(test)]
mod tests;
