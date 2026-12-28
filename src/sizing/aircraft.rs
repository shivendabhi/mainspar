//! What sizing finds.

use crate::Scalar;
use crate::aero::{Drag, Flight, Stall};
use crate::design::Design;
use crate::goal::{Flown, Goal};
use crate::loads::GRAVITY;
use crate::mass::MassList;
use crate::power::OperatingPoint;
use crate::sizing::{Requirement, Unknowns};

/// One aircraft, and what it does on the mission.
#[derive(Debug, Clone, PartialEq)]
pub struct Aircraft<T = f64> {
    /// The numbers that sizing found, and those that the brief fixed.
    pub unknowns: Unknowns<T>,
    pub design: Design<T>,
    /// What the goal can rate.
    pub flown: Flown<T>,
    /// See [`Goal::log_burden`].
    pub(crate) log_burden: T,
    /// The parts, with the known masses in place. They add up to the takeoff mass.
    pub masses: MassList<T>,
    /// The parts without known masses, for [`MassUpdates::new`](crate::updates::MassUpdates::new).
    pub calculated: MassList<T>,
    pub cruise: Flight<T>,
    pub performance: Performance<T>,
    pub requirements: Vec<Requirement<T>>,
    /// Unknowns that stopped at the edge of what the models cover. They hold the design
    /// back as much as a requirement does.
    pub at_model_limit: Vec<&'static str>,
}

impl Aircraft {
    /// See [`Goal::log_burden`].
    pub(crate) fn burden(&self, goal: &Goal) -> f64 {
        goal.convert(goal.merit(&self.flown))
    }
}

/// What [`size`](super::size) finds.
#[derive(Debug, Clone, PartialEq)]
pub enum Outcome {
    /// The best aircraft of the concept.
    Solved(Box<Aircraft>),
    /// No aircraft of the concept flies the mission.
    DoesNotClose {
        /// The demands of the mission that the closest aircraft misses, and by how much. It is
        /// empty when the search finds no aircraft even without them.
        limiting: Vec<Requirement<f64>>,
    },
}

/// What the aircraft does on its mission.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Performance<T> {
    /// In cruise, in newtons.
    pub lift: T,
    pub drag: Drag<T>,
    /// Distance from the centre of gravity to the neutral point, divided by the mean chord of
    /// the wing.
    pub static_margin: T,
    pub stall: Stall<T>,
    /// Shaft speeds are in radians per second.
    pub cruise_shaft_speed: T,
    pub cruise_power: OperatingPoint<T>,
    pub climb_shaft_speed: T,
    pub climb_power: OperatingPoint<T>,
    /// Time for the whole distance, in seconds.
    pub flight_time: T,
    /// Energy that the mission takes out of the battery, in joules.
    pub energy_used: T,
    /// Energy of the full battery, in joules.
    pub stored_energy: T,
}

impl<T: Scalar> Performance<T> {
    /// In level flight, the wing and tail hold up the whole aircraft.
    pub fn takeoff_mass(&self) -> T {
        self.lift / GRAVITY
    }
}
