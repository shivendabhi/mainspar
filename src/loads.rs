//! Limit loads in flight and on landing.

use std::f64::consts::PI;

use crate::Scalar;
use crate::design::Surface;

pub const GRAVITY: f64 = 9.80665;

/// What the structure must survive.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoadRequirements<T = f64> {
    pub manoeuvre_factor: f64,
    /// Highest airspeed. The wing cannot make more lift than it does here.
    pub airspeed: T,
    pub air_density: f64,
    /// Speed of a sharp vertical gust met at `airspeed`. Zero leaves gusts out.
    pub gust_speed: f64,
    /// Ultimate load divided by limit load.
    pub safety_factor: f64,
    pub landing_factor: f64,
    /// The largest lift coefficient that the wing can reach.
    pub wing_max_lift: f64,
    /// The largest lift coefficient that the tail can reach.
    pub tail_max_lift: f64,
    /// Largest tip deflection at limit load, divided by the semispan.
    pub max_tip_deflection: Option<f64>,
}

/// Limit loads, in newtons.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LimitLoads<T> {
    pub wing: T,
    /// Load on each square metre of tail.
    pub tail_pressure: T,
}

impl LoadRequirements {
    /// The same requirements at an airspeed that depends on the design.
    pub fn at_airspeed<T>(self, airspeed: T) -> LoadRequirements<T> {
        LoadRequirements {
            airspeed,
            manoeuvre_factor: self.manoeuvre_factor,
            air_density: self.air_density,
            gust_speed: self.gust_speed,
            safety_factor: self.safety_factor,
            landing_factor: self.landing_factor,
            wing_max_lift: self.wing_max_lift,
            tail_max_lift: self.tail_max_lift,
            max_tip_deflection: self.max_tip_deflection,
        }
    }
}

impl<T: Scalar> LoadRequirements<T> {
    pub fn limit_loads(&self, wing: &Surface<T>, mass: T) -> LimitLoads<T> {
        let weight = mass * GRAVITY;
        let factor = larger(
            T::from(self.manoeuvre_factor),
            self.gust_factor(wing, weight),
        );
        let pressure = self.airspeed.powi(2) * (0.5 * self.air_density);
        let stall = wing.area() * pressure * self.wing_max_lift;
        let lift = smaller(weight * factor, stall);
        let pressure_at_stall = lift / (wing.area() * self.wing_max_lift);
        LimitLoads {
            wing: lift,
            tail_pressure: pressure_at_stall * self.tail_max_lift,
        }
    }

    /// Pratt's gust formula, as used in FAR 23.341.
    fn gust_factor(&self, wing: &Surface<T>, weight: T) -> T {
        let loading = weight / wing.area();
        let aspect_ratio = wing.span / wing.mean_chord();
        let lift_slope = aspect_ratio * 2.0 * PI / (aspect_ratio + 2.0);
        let mass_ratio =
            loading * 2.0 / (wing.mean_chord() * lift_slope * self.air_density * GRAVITY);
        let alleviation = mass_ratio * 0.88 / (mass_ratio + 5.3);
        let gust = self.airspeed * (self.gust_speed * self.air_density);
        alleviation * lift_slope * gust / (loading * 2.0) + 1.0
    }
}

pub(crate) fn larger<T: Scalar>(a: T, b: T) -> T {
    if a > b { a } else { b }
}

pub(crate) fn smaller<T: Scalar>(a: T, b: T) -> T {
    if a < b { a } else { b }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WING: Surface<f64> = Surface {
        span: 10.0,
        root_chord: 1.0,
        tip_chord: 1.0,
        thickness_ratio: 0.12,
    };

    fn requirements(airspeed: f64, gust_speed: f64) -> LoadRequirements {
        LoadRequirements {
            manoeuvre_factor: 3.0,
            airspeed,
            air_density: 1.2,
            gust_speed,
            safety_factor: 1.5,
            landing_factor: 4.0,
            wing_max_lift: 1.5,
            tail_max_lift: 0.75,
            max_tip_deflection: None,
        }
    }

    fn mass(weight: f64) -> f64 {
        weight / GRAVITY
    }

    #[test]
    fn manoeuvre_sets_the_load_without_a_gust() {
        let loads = requirements(60.0, 0.0).limit_loads(&WING, mass(1000.0));
        assert!((loads.wing - 3000.0).abs() < 1e-9);
        // The wing reaches 3000 N at 200 Pa, where the tail makes 150 Pa.
        assert!((loads.tail_pressure - 150.0).abs() < 1e-9);
    }

    #[test]
    fn a_weak_gust_leaves_the_manoeuvre_load() {
        let loads = requirements(60.0, 1.0).limit_loads(&WING, mass(10_000.0));
        assert!((loads.wing - 30_000.0).abs() < 1e-9);
    }

    #[test]
    fn gust_load_matches_hand_calculation() {
        // W/S = 1000 Pa, a = 2 pi 10 / 12 = 5.2360 per radian.
        // mu = 2000 / (1.2 * 5.2360 * 9.80665) = 32.459
        // K = 0.88 * 32.459 / 37.759 = 0.75648
        // n = 1 + 0.75648 * 1.2 * 15 * 60 * 5.2360 / 2000 = 3.1389
        // The wing stalls at 0.5 * 1.2 * 3600 * 10 * 1.5 = 32400 N, just above it.
        let loads = requirements(60.0, 15.0).limit_loads(&WING, mass(10_000.0));
        assert!((loads.wing - 31_389.0).abs() < 2.0, "{}", loads.wing);
    }

    #[test]
    fn stall_caps_the_flight_load() {
        // At 20 m/s the wing makes at most 0.5 * 1.2 * 400 * 10 * 1.5 = 3600 N.
        for gust_speed in [0.0, 15.0] {
            let loads = requirements(20.0, gust_speed).limit_loads(&WING, mass(2000.0));
            assert!((loads.wing - 3600.0).abs() < 1e-9);
        }
    }
}
