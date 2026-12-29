//! What to size an aircraft for.

use std::sync::Arc;

use serde::Deserialize;

use crate::aero::Airfoil;
use crate::corrections::Corrections;
use crate::design::{Concept, TailShape};
use crate::goal::{Goal, Range};
use crate::material::Properties;
use crate::mission::{BriefError, Mission, Rules, check_all, is_positive, is_zero_or_more};
use crate::sizing::{NAMES, Unknowns};
use crate::structure::Style;

/// What to size an aircraft for, and how it is built.
#[derive(Debug, Clone)]
pub struct Brief {
    pub mission: Mission,
    /// What makes one aircraft that flies the mission better than another.
    pub goal: Goal,
    pub rules: Rules,
    pub style: Style,
    /// Of the wing. With [`Airfoil::generic`], sizing chooses the camber and the thickness. Any
    /// other airfoil brings its own.
    pub airfoil: Arc<Airfoil>,
    /// Materials, allowances, and stock sizes. Start from [`Properties::standard`].
    pub properties: Properties,
    pub avionics: Avionics,
    /// Voltage of the full battery with no current.
    pub battery_voltage: f64,
    /// Numbers that sizing must keep, such as a wing span. It finds the others around them.
    pub fixed: Unknowns<Option<f64>>,
    /// Better numbers than the models have. [`Brief::correct`] adds them.
    pub corrections: Corrections,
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
    /// The ranges of payload mass and distance that a score leaves open.
    pub(super) fn open(&self) -> (Option<Range>, Option<Range>) {
        match &self.goal {
            Goal::Lightest => (None, None),
            Goal::Highest(score) => (score.payload_mass, score.distance),
        }
    }

    /// The numbers that the mission and the airfoil set.
    pub(super) fn set(&self) -> Unknowns<Option<f64>> {
        let (payload_mass, distance) = self.open();
        let airfoil = self.airfoil.proportions();
        Unknowns {
            payload_mass: payload_mass.is_none().then_some(self.mission.payload.mass),
            distance: distance.is_none().then_some(self.mission.distance),
            wing_camber: airfoil.map(|[camber, _]| camber),
            wing_thickness: airfoil.map(|[_, thickness]| thickness),
            ..Unknowns::default()
        }
    }

    /// The numbers that sizing does not find.
    pub(crate) fn given(&self) -> Unknowns<Option<f64>> {
        let mut given = self.set();
        for name in NAMES {
            given[name] = given[name].or(self.fixed[name]);
        }
        given
    }

    /// The mission, with the middle of each range that a score leaves open.
    pub(crate) fn middle_mission(&self) -> Mission {
        let (payload_mass, distance) = self.open();
        let mut mission = self.mission;
        if let Some((low, high)) = payload_mass {
            mission.payload.mass = 0.5 * (low + high);
        }
        if let Some((low, high)) = distance {
            mission.distance = (low * high).sqrt();
        }
        mission
    }

    /// Lowest cruise airspeed that keeps away from the stall.
    pub(crate) fn lowest_airspeed(&self) -> f64 {
        self.rules.stall_margin * self.mission.stall_speed
    }

    pub(super) fn check(&self, concept: Concept) -> Result<(), BriefError> {
        /// The panels of a V tail lie flatter with less. Close to the wake of the wing, the
        /// lattice gives them a false force.
        const FLATTEST: f64 = 0.004;
        // A mission that is open up to a long distance need not be one at a short one.
        let (payload_mass, distance) = self.open();
        let is_range = |(low, high): Range, lowest: bool| lowest && low < high && high.is_finite();
        check_all([
            (
                payload_mass.is_none_or(|range| is_range(range, range.0 >= 0.0)),
                "a range of payload masses from zero or more upwards",
            ),
            (
                distance.is_none_or(|range| is_range(range, range.0 > 0.0)),
                "a range of distances from above zero upwards",
            ),
            (
                self.airfoil.proportions().is_none()
                    || self.fixed.wing_camber.is_none() && self.fixed.wing_thickness.is_none(),
                "either an airfoil or a fixed wing camber and thickness, and not both",
            ),
            (
                self.fixed.payload_mass.is_none() && self.fixed.distance.is_none(),
                "its payload mass and distance in the mission, and not among the fixed numbers",
            ),
        ])?;
        let farthest = Mission {
            distance: distance.map_or(self.mission.distance, |(_, high)| high),
            ..self.mission
        };
        farthest.check()?;
        check_all([
            (
                (self.lowest_airspeed() - farthest.headwind) * farthest.climb_time()
                    <= farthest.distance,
                "a distance at least as long as the climb covers at the lowest cruise airspeed",
            ),
            (
                (self.fixed.airspeed).is_none_or(|airspeed| airspeed > farthest.headwind),
                "a fixed airspeed above the headwind",
            ),
        ])?;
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
