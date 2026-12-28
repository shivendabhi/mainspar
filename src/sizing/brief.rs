//! What to size an aircraft for.

use serde::Deserialize;

use crate::design::{Concept, TailShape};
use crate::material::Properties;
use crate::mission::{BriefError, Mission, Rules, check_all, is_positive, is_zero_or_more};
use crate::sizing::Unknowns;
use crate::structure::Style;
use crate::updates::MassUpdates;

/// What to size an aircraft for, and how it is built.
#[derive(Debug, Clone, PartialEq)]
pub struct Brief {
    pub mission: Mission,
    pub rules: Rules,
    pub style: Style,
    /// Materials, allowances, and stock sizes. Start from [`Properties::standard`].
    pub properties: Properties,
    pub avionics: Avionics,
    /// Voltage of the full battery with no current.
    pub battery_voltage: f64,
    /// Numbers that sizing must keep, such as a wing span. It finds the others around them.
    pub fixed: Unknowns<Option<f64>>,
    /// Known masses. They replace calculated ones at every step of the sizing.
    pub updates: MassUpdates,
}

/// Autopilot, radio, servos, and wiring.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Avionics {
    pub mass: f64,
    /// Drawn for the whole flight.
    pub power: f64,
    /// Extra servos and hinges of a flapped wing. Plain wings do not use it.
    pub flap_mass: f64,
}

impl Brief {
    pub(super) fn check(&self, concept: Concept) -> Result<(), BriefError> {
        /// The panels of a V tail lie flatter with less. Close to the wake of the wing, the
        /// lattice gives them a false force.
        const FLATTEST: f64 = 0.004;
        self.mission.check()?;
        self.rules.check()?;
        let avionics = &self.avionics;
        check_all([
            (
                is_zero_or_more(avionics.mass),
                "an avionics mass of zero or more",
            ),
            (
                is_zero_or_more(avionics.power),
                "an avionics power of zero or more",
            ),
            (
                is_zero_or_more(avionics.flap_mass),
                "a flap mass of zero or more",
            ),
            (
                is_positive(self.battery_voltage),
                "a battery voltage above zero",
            ),
            (
                concept.tail != TailShape::Vee
                    || self.rules.fin_volume >= FLATTEST * self.rules.tail_volume,
                "a fin volume of at least 0.004 times the tail volume for a V tail",
            ),
        ])
    }
}
