//! Finds the lightest aircraft of one concept that flies a mission.
//!
//! `problem.rs` is the place to start reading. It takes a set of unknowns through lift,
//! drag, power, energy, and mass, in the order in which an engineer works them out.
//! `requirements.rs` lists everything that the aircraft must then meet, and `search.rs`
//! looks for the lightest one that does.

mod brief;
mod geometry;
mod problem;
mod requirements;
mod search;
mod unknowns;
mod weighing;

use thiserror::Error;

pub use brief::{Avionics, Brief};
pub(crate) use problem::Problem;
pub use requirements::{Kind, Measure, Requirement};
pub(crate) use search::Found;

use crate::aero::{AeroError, Aerodynamics};
use crate::design::{Concept, Outcome};
use crate::material::PropertyError;
use crate::mission::MissionError;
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
    Mission(#[from] MissionError),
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
