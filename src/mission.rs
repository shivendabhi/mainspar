//! What the aircraft must do, and the design rules that it must meet.

use serde::Deserialize;
use thiserror::Error;

use crate::Scalar;
use crate::aero::Air;
use crate::loads::{LoadRequirements, WingStiffness};

/// A flight in one direction at a constant airspeed.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mission {
    pub payload: Payload,
    /// Distance over the ground.
    pub distance: f64,
    /// For the whole distance. The climb is part of it.
    pub time_limit: f64,
    /// Wind against the aircraft for the whole distance.
    pub headwind: f64,
    /// Highest airspeed at which the aircraft may stall, at takeoff mass.
    pub stall_speed: f64,
    /// Lowest rate of climb at cruise speed.
    pub climb_rate: f64,
    /// Height that the aircraft climbs after launch.
    pub climb_height: f64,
    /// Height above sea level, for the density of the air.
    pub altitude: f64,
    /// Temperature of the air in kelvin.
    pub temperature: f64,
    /// Share of the battery energy that is left at landing.
    pub battery_reserve: f64,
    /// Highest takeoff mass, if there is a limit.
    #[serde(default)]
    pub max_takeoff_mass: Option<f64>,
    /// Longest wing span, if there is a limit.
    #[serde(default)]
    pub max_wing_span: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Payload {
    pub mass: f64,
    /// Length, width, and height. The length lies along the body.
    pub size: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Error)]
#[error("the brief needs {0}")]
pub struct BriefError(&'static str);

/// The first of `checks` that is not met becomes the error.
pub(crate) fn check_all(
    checks: impl IntoIterator<Item = (bool, &'static str)>,
) -> Result<(), BriefError> {
    match checks.into_iter().find(|(met, _)| !met) {
        Some((_, needed)) => Err(BriefError(needed)),
        None => Ok(()),
    }
}

pub(crate) fn is_positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

pub(crate) fn is_zero_or_more(value: f64) -> bool {
    value.is_finite() && value >= 0.0
}

impl Mission {
    pub fn air(&self) -> Air {
        standard_air(self.altitude, self.temperature)
    }

    pub(crate) fn check(&self) -> Result<(), BriefError> {
        check_all([
            (
                is_zero_or_more(self.payload.mass),
                "a payload mass of zero or more",
            ),
            (
                self.payload.size.into_iter().all(is_positive),
                "a payload with a size",
            ),
            (is_positive(self.distance), "a distance above zero"),
            (is_positive(self.time_limit), "a time limit above zero"),
            (is_zero_or_more(self.headwind), "a headwind of zero or more"),
            (is_positive(self.stall_speed), "a stall speed above zero"),
            (is_positive(self.climb_rate), "a climb rate above zero"),
            (
                is_zero_or_more(self.climb_height),
                "a climb height of zero or more",
            ),
            (
                self.climb_time() < self.time_limit,
                "a time limit longer than the climb",
            ),
            (
                (0.0..1.0).contains(&self.battery_reserve),
                "a battery reserve from 0 up to 1",
            ),
            // `standard_air` holds below 11 km.
            (
                (-500.0..=11e3).contains(&self.altitude),
                "an altitude from -500 to 11,000 m",
            ),
            // Air that an aircraft can meet. This also turns away degrees Celsius.
            (
                (200.0..=340.0).contains(&self.temperature),
                "a temperature from 200 to 340 K",
            ),
            (
                self.max_takeoff_mass.is_none_or(is_positive),
                "a highest takeoff mass above zero",
            ),
            (
                self.max_wing_span.is_none_or(is_positive),
                "a longest wing span above zero",
            ),
        ])
    }

    /// Lowest airspeed that covers a distance in time.
    pub fn slowest_cruise<T: Scalar>(&self, distance: T) -> T {
        distance / self.time_limit + self.headwind
    }

    pub fn climb_time(&self) -> f64 {
        self.climb_height / self.climb_rate
    }

    /// Time for a whole distance, with the climb.
    pub fn flight_time<T: Scalar>(&self, distance: T, airspeed: T) -> T {
        (airspeed - self.headwind).recip() * distance
    }

    /// Energy that a flight of `time` takes out of the battery. The powers are those that leave the
    /// store of the battery in cruise and in the climb, and the avionics draw theirs all the
    /// time.
    ///
    /// This is the range equation of an electric aircraft. In a cruise without wind, the
    /// power is `weight * airspeed / (lift_to_drag * efficiency)` and the time is
    /// `distance / airspeed`, so that
    /// `distance = energy * efficiency * lift_to_drag / weight`, as Breguet has it.
    pub fn energy_used<T: Scalar>(
        &self,
        time: T,
        cruise_power: T,
        climb_power: T,
        avionics_power: f64,
    ) -> T {
        cruise_power * time
            + (climb_power - cruise_power) * self.climb_time()
            + time * avionics_power
    }
}

/// Air of the ISO 2533 standard atmosphere at an altitude below 11 km, with its
/// temperature changed to `temperature` in kelvin.
pub fn standard_air(altitude: f64, temperature: f64) -> Air {
    const GAS_CONSTANT: f64 = 287.053;
    let pressure = 101_325.0 * (1.0 - 2.25577e-5 * altitude).powf(5.25588);
    Air {
        density: pressure / (GAS_CONSTANT * temperature),
        // Sutherland's law.
        viscosity: 1.458e-6 * temperature.powf(1.5) / (temperature + 110.4),
    }
}

/// Design rules that hold for every mission. The defaults are assumptions.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Rules {
    /// Distance from the centre of gravity to the neutral point, divided by the
    /// mean chord of the wing.
    pub static_margin: f64,
    /// Lift in a manoeuvre, divided by weight.
    pub manoeuvre_factor: f64,
    /// Speed of a sharp vertical gust.
    pub gust_speed: f64,
    /// Ultimate load divided by limit load.
    pub safety_factor: f64,
    /// Load of a hard landing on the tail and on the mount of the landing gear, divided by the
    /// weight that they carry.
    pub landing_factor: f64,
    /// Lowest cruise airspeed, divided by the stall speed of the mission.
    pub stall_margin: f64,
    /// Highest airspeed that the structure is built for, divided by the cruise airspeed.
    pub speed_margin: f64,
    /// Largest angle that the air turns the wing tips through in level flight at the highest
    /// airspeed, in radians.
    pub wing_twist: f64,
    /// Lowest airspeed at which the wing may twist off, divided by the highest airspeed.
    pub twist_off_margin: f64,
    /// Area of the horizontal tail times tail arm, divided by wing area times mean chord.
    /// For a V tail, the area is that of the level tail it stands for.
    pub tail_volume: f64,
    /// Fin area times tail arm, divided by wing area times wing span. For a V tail, the area
    /// is that of the fin it stands for.
    pub fin_volume: f64,
    /// Largest angle that a boom bends through under the limit tail load, in radians.
    pub boom_slope: f64,
    /// Largest lift coefficient of the tail, up or down.
    pub tail_max_lift: f64,
    /// Smallest propeller diameter in front of a body, divided by the mean of the body's
    /// width and height. The body slows the air behind a smaller propeller too much for
    /// the power model.
    pub propeller_to_body: f64,
    /// Length of the body behind the payload, divided by its width or height, whichever is
    /// larger. Air leaves a shorter tail cone, and the drag formula does not cover that.
    pub tail_cone: f64,
    /// Highest speed of the propeller tips.
    pub tip_speed: f64,
}

impl Default for Rules {
    fn default() -> Self {
        Self {
            static_margin: 0.05,
            // The former FAR 23 normal category.
            manoeuvre_factor: 3.8,
            gust_speed: 9.0,
            safety_factor: 1.5,
            landing_factor: 4.0,
            // As on the approach of a light aircraft.
            stall_margin: 1.3,
            speed_margin: 1.25,
            // As much as the washout of the wing.
            wing_twist: 0.035,
            // As the former FAR 23.629 asks of a calculation.
            twist_off_margin: 1.2,
            // Assumptions, near the low end of what light aircraft have.
            tail_volume: 0.5,
            fin_volume: 0.04,
            // The tail loses about a tenth of its effect.
            boom_slope: 0.02,
            tail_max_lift: 0.8,
            // The body covers a quarter of the propeller disc.
            propeller_to_body: 2.0,
            // The walls close at about 12 degrees.
            tail_cone: 2.0,
            // Half the speed of sound. The blade model leaves out compressibility.
            tip_speed: 170.0,
        }
    }
}

impl Rules {
    pub(crate) fn check(&self) -> Result<(), BriefError> {
        check_all([
            (self.static_margin.is_finite(), "a static margin"),
            (
                is_positive(self.manoeuvre_factor),
                "a manoeuvre load above zero",
            ),
            (
                is_zero_or_more(self.gust_speed),
                "a gust speed of zero or more",
            ),
            (
                is_positive(self.safety_factor),
                "a safety factor above zero",
            ),
            (
                is_positive(self.landing_factor),
                "a landing load above zero",
            ),
            (is_positive(self.stall_margin), "a stall margin above zero"),
            (is_positive(self.speed_margin), "a speed margin above zero"),
            (
                is_positive(self.wing_twist),
                "a greatest wing twist above zero",
            ),
            (
                is_positive(self.twist_off_margin),
                "a margin to the twist-off speed above zero",
            ),
            (is_positive(self.tail_volume), "a tail volume above zero"),
            (is_positive(self.fin_volume), "a fin volume above zero"),
            (is_positive(self.boom_slope), "a boom slope above zero"),
            (
                is_positive(self.tail_max_lift),
                "a greatest tail lift above zero",
            ),
            (
                is_positive(self.propeller_to_body),
                "a propeller over body width above zero",
            ),
            (is_positive(self.tail_cone), "a tail cone length above zero"),
            (
                is_positive(self.tip_speed),
                "a propeller tip speed above zero",
            ),
        ])
    }

    pub(crate) fn loads<T: Scalar>(&self, mission: &Mission, cruise: T) -> LoadRequirements<T> {
        // Both are assumptions. The wing has its flaps up at the speeds that load it most.
        const WING_MAX_LIFT: f64 = 1.5;
        const MAX_TIP_DEFLECTION: f64 = 0.15;
        LoadRequirements {
            manoeuvre_factor: self.manoeuvre_factor,
            airspeed: cruise * self.speed_margin,
            air_density: mission.air().density,
            gust_speed: self.gust_speed,
            safety_factor: self.safety_factor,
            landing_factor: self.landing_factor,
            wing_max_lift: WING_MAX_LIFT,
            tail_max_lift: self.tail_max_lift,
            max_tip_deflection: Some(MAX_TIP_DEFLECTION),
            wing_stiffness: WingStiffness::calculated(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fixtures::brief;
    use crate::loads::GRAVITY;

    #[test]
    fn the_structure_is_built_for_more_than_the_cruise_airspeed() {
        let mission = brief().mission;
        assert_eq!(Rules::default().loads(&mission, 20.0).airspeed, 25.0);
    }

    #[test]
    fn air_matches_the_published_atmosphere() {
        let sea_level = standard_air(0.0, 288.15);
        assert!((sea_level.density - 1.2250).abs() < 1e-4);
        assert!((sea_level.viscosity - 1.7894e-5).abs() < 1e-9);
        let high = standard_air(2000.0, 275.15);
        assert!((high.density - 1.0066).abs() < 2e-4, "{}", high.density);
    }

    /// 5 kg at a lift to drag ratio of 12 and an efficiency of 60%, for 100 km.
    #[test]
    fn a_cruise_alone_flies_the_distance_of_the_breguet_equation() {
        let mission = Mission {
            headwind: 0.0,
            climb_height: 0.0,
            ..brief().mission
        };
        let (weight, lift_to_drag, efficiency) = (5.0 * GRAVITY, 12.0, 0.6);
        for airspeed in [15.0, 30.0] {
            let power = weight * airspeed / (lift_to_drag * efficiency);
            let time = mission.flight_time(mission.distance, airspeed);
            let energy = mission.energy_used(time, power, 3.0 * power, 0.0);
            let distance = energy * efficiency * lift_to_drag / weight;
            assert!((distance / mission.distance - 1.0).abs() < 1e-12);
        }
    }

    /// 100 km at 25 m/s against 5 m/s takes 5000 s, and 120 m at 2 m/s takes 60 s of it.
    #[test]
    fn wind_climb_and_avionics_add_energy() {
        let mission = brief().mission;
        let time = mission.flight_time(mission.distance, 25.0);
        assert_eq!(mission.energy_used(time, 100.0, 300.0, 10.0), 562e3);
    }
}
