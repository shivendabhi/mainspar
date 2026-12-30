//! The body, the boom, the landing gear, and the equipment of a finished aircraft as parts.

mod boom;
mod hull;
#[cfg(test)]
mod tests;

use std::collections::BTreeMap;

use serde::Serialize;

use super::{Part, PartsError, masses, step_of};
use crate::sizing::{Aircraft, Brief, SizingError};
use hull::{Hull, Walls};

/// The body of an aircraft as parts, with its boom. Coordinates are in metres from the nose,
/// x aft, y to the right, and z up, with the chord at the wing root level. The wing sits on the
/// body.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BodyParts {
    /// Each solid of the airframe.
    pub parts: Vec<Part>,
}

impl BodyParts {
    /// The parts of an aircraft that was sized for `brief`.
    pub fn new(brief: &Brief, aircraft: &Aircraft) -> Result<Self, PartsError> {
        let construction = brief.style.construction(&brief.properties);
        let construction = construction.map_err(SizingError::from)?;
        let walls = Walls::new(brief, &construction.body)?;
        let body = &aircraft.design.body;
        let axis = body
            .boom
            .is_some()
            .then(|| boom::axis(&aircraft.design, &walls));
        let hull = Hull::new(body, walls, axis)?;
        let mut parts = Vec::new();
        if let Some(height) = axis {
            parts.push(boom::part(brief, &construction, aircraft, &hull, height)?);
        }
        Ok(Self { parts })
    }

    /// Mass of each line of the mass list that has parts here.
    pub fn masses(&self) -> BTreeMap<&str, f64> {
        masses(&self.parts)
    }

    /// The text of a STEP file with every solid.
    pub fn step(&self) -> String {
        step_of("body", self.parts.iter())
    }
}

/// `component` is the start of its lines in the mass list.
fn misfit(component: &'static str, part: &'static str, distance: f64) -> PartsError {
    PartsError::DoesNotFit {
        component,
        part,
        distance,
    }
}
