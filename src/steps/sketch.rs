//! An aircraft from guesses and hand equations.

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

use crate::design::Battery;
use crate::loads::GRAVITY;
use crate::mission::{BriefError, check_all, is_positive, is_zero_or_more};
use crate::sizing::{Brief, Models, Unknowns};

/// What an engineer assumes before there is an aircraft. The defaults are assumptions for
/// a small battery aircraft.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Guesses {
    /// In cruise. The first sketch uses it, before there is a wing.
    pub lift_to_drag: f64,
    /// Thrust times airspeed, divided by the power that leaves the store of the battery.
    pub efficiency: f64,
    /// Mass of everything but the battery, payload, and avionics, divided by takeoff mass.
    pub empty_share: f64,
    /// Lift coefficient of the wing at the stall.
    pub max_lift: f64,
    /// Drag coefficient without lift, on the wing area.
    pub zero_lift_drag: f64,
    /// Induced drag of an ellipse of lift, divided by that of the aircraft.
    pub span_efficiency: f64,
    pub aspect_ratio: f64,
    /// Airfoil thickness divided by chord.
    pub wing_thickness: f64,
    /// Height of the airfoil's camber line, divided by chord.
    pub wing_camber: f64,
    /// Tip chord divided by root chord.
    pub wing_taper: f64,
    /// Tail arm divided by wing span.
    pub tail_arm: f64,
}

impl Default for Guesses {
    fn default() -> Self {
        Self {
            lift_to_drag: 12.0,
            efficiency: 0.6,
            empty_share: 0.35,
            max_lift: 1.3,
            zero_lift_drag: 0.025,
            span_efficiency: 0.8,
            aspect_ratio: 10.0,
            wing_thickness: 0.12,
            wing_camber: 0.03,
            wing_taper: 0.7,
            tail_arm: 0.4,
        }
    }
}

/// An aircraft of a few numbers, from the range equation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Sketch {
    pub airspeed: f64,
    pub lift_to_drag: f64,
    /// Mass of the battery divided by takeoff mass. A mission whose battery and empty mass
    /// leave nothing for the payload does not close.
    pub battery_share: f64,
    /// `None` when the mission does not close.
    pub takeoff_mass: Option<f64>,
}

impl Guesses {
    pub(super) fn check(&self) -> Result<(), BriefError> {
        let above_zero = [
            self.lift_to_drag,
            self.efficiency,
            self.max_lift,
            self.zero_lift_drag,
            self.span_efficiency,
            self.aspect_ratio,
            self.wing_thickness,
            self.wing_taper,
            self.tail_arm,
        ];
        check_all([
            (
                above_zero.into_iter().all(is_positive),
                "guesses above zero, apart from the empty share and the camber",
            ),
            (
                is_zero_or_more(self.empty_share) && is_zero_or_more(self.wing_camber),
                "guesses of zero or more for the empty share and the camber",
            ),
        ])
    }

    /// The range equation with the guess for lift over drag at the slowest airspeed that is
    /// possible, and with a drag estimate at that airspeed and faster ones.
    pub(super) fn sketches(&self, brief: &Brief, models: &Models) -> (Sketch, Vec<Sketch>) {
        /// Shares of the slowest airspeed.
        const FASTER: [f64; 6] = [1.0, 1.1, 1.2, 1.3, 1.4, 1.5];
        let mission = brief.middle_mission();
        let slowest = mission
            .slowest_cruise(mission.distance)
            .max(brief.lowest_airspeed());
        let airspeeds = match brief.fixed.airspeed {
            Some(airspeed) => vec![airspeed],
            None => FASTER.map(|share| share * slowest).to_vec(),
        };
        let closure = self.sketch(brief, models, airspeeds[0], self.lift_to_drag);
        let sketches = airspeeds.into_iter().map(|airspeed| {
            let lift_to_drag = self.lift_to_drag_at(brief, airspeed);
            self.sketch(brief, models, airspeed, lift_to_drag)
        });
        (closure, sketches.collect())
    }

    /// The shape of the lightest sketch, or `None` when none closes.
    pub(super) fn first_shape(
        &self,
        brief: &Brief,
        sketches: &[Sketch],
    ) -> Option<Unknowns<Option<f64>>> {
        let closed = sketches
            .iter()
            .filter_map(|sketch| Some((sketch.takeoff_mass?, sketch.airspeed)));
        let (mass, airspeed) = closed.min_by(|a, b| a.0.total_cmp(&b.0))?;
        let widest = brief.mission.max_wing_span.unwrap_or(f64::INFINITY);
        let span = (self.wing_area(brief, mass) * self.aspect_ratio)
            .sqrt()
            .min(widest);
        Some(Unknowns {
            airspeed: Some(airspeed),
            wing_span: Some(span),
            wing_thickness: Some(self.wing_thickness),
            wing_camber: Some(self.wing_camber),
            wing_taper: Some(self.wing_taper),
            tail_arm: Some(self.tail_arm * span),
            ..Unknowns::default()
        })
    }

    /// The takeoff mass that closes the range equation at one airspeed.
    ///
    /// Without wind, avionics, and climb, the share of the battery is
    /// `distance * g / (energy per kilogram * efficiency * lift_to_drag)`, as Breguet has it.
    fn sketch(&self, brief: &Brief, models: &Models, airspeed: f64, lift_to_drag: f64) -> Sketch {
        let (mission, avionics) = (brief.middle_mission(), &brief.avionics);
        let kilogram = Battery {
            mass: 1.0,
            voltage: brief.battery_voltage,
        };
        let usable = models.power.stored_energy(&kilogram) * (1.0 - mission.battery_reserve);
        let time = mission.flight_time(mission.distance, airspeed);
        // The aircraft flies this far through the air, and climbs besides.
        let work = GRAVITY * (airspeed * time / lift_to_drag + mission.climb_height);
        let for_flight = work / (self.efficiency * usable);
        let for_avionics = avionics.power * time / usable;
        let left = 1.0 - self.empty_share - for_flight;
        let takeoff_mass =
            (left > 0.0).then_some((mission.payload.mass + avionics.mass + for_avionics) / left);
        Sketch {
            airspeed,
            lift_to_drag,
            battery_share: for_flight + takeoff_mass.map_or(0.0, |mass| for_avionics / mass),
            takeoff_mass,
        }
    }

    /// Lift over drag at an airspeed, for a wing that just meets the stall speed. The wing
    /// loading then follows from the stall speed, whatever the aircraft weighs.
    fn lift_to_drag_at(&self, brief: &Brief, airspeed: f64) -> f64 {
        let lift = self.max_lift * (brief.mission.stall_speed / airspeed).powi(2);
        let induced = lift * lift / (PI * self.span_efficiency * self.aspect_ratio);
        lift / (self.zero_lift_drag + induced)
    }

    /// Area of the wing that carries `mass` at the stall speed.
    fn wing_area(&self, brief: &Brief, mass: f64) -> f64 {
        let mission = &brief.mission;
        let pressure = 0.5 * mission.air().density * mission.stall_speed.powi(2);
        mass * GRAVITY / (pressure * self.max_lift)
    }
}
