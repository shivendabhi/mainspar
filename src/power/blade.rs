//! Thrust and torque of a propeller from strips of its blades.
//!
//! Each strip is solved for the angle of the flow through it, after Ning, "A
//! simple solution method for the blade element momentum equations with
//! guaranteed convergence", Wind Energy 17, 2014, with the signs of a propeller
//! and the losses of Prandtl at the tip and the hub.

use std::f64::consts::{FRAC_PI_2, PI};

use num_dual::{Dual64, first_derivative};

use crate::Scalar;
use crate::aero::Air;
use crate::power::PowerError;
use crate::power::polar::Polar;

pub(super) const BLADES: f64 = 2.0;
const STRIPS: usize = 12;
/// The blade starts here, as a fraction of the radius.
const HUB: f64 = 0.15;
/// Share of the thrust that may come from strips outside the range of the airfoil
/// table. A propeller that stands still has stalled strips near its hub.
const UNTRUSTED_SHARE: f64 = 0.5;

/// Chord and blade angle along one blade.
#[derive(Debug, Clone, PartialEq)]
pub struct BladeGeometry {
    pub stations: Vec<Station>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Station {
    /// Radius divided by the tip radius.
    pub radius: f64,
    /// Chord divided by the tip radius.
    pub chord: f64,
    /// Angle from the plane of rotation, in radians.
    pub twist: f64,
}

impl BladeGeometry {
    /// Chord and twist at a radius fraction, on straight lines between stations.
    fn at(&self, radius: f64) -> (f64, f64) {
        let after = self
            .stations
            .iter()
            .position(|station| station.radius >= radius)
            .unwrap_or(self.stations.len() - 1)
            .max(1);
        let (a, b) = (self.stations[after - 1], self.stations[after]);
        let t = ((radius - a.radius) / (b.radius - a.radius)).clamp(0.0, 1.0);
        (
            a.chord + (b.chord - a.chord) * t,
            a.twist + (b.twist - a.twist) * t,
        )
    }
}

/// How the blade angle runs from hub to tip.
#[derive(Debug, Clone, Copy)]
pub(super) enum Twist<T> {
    /// Every strip would screw forward by this pitch, divided by the diameter.
    ConstantPitch(T),
    /// The angles of the geometry.
    Measured,
}

/// What one strip sees.
#[derive(Clone, Copy)]
struct Strip<T> {
    radius_fraction: f64,
    twist: T,
    /// Blade chord times blade count, divided by the circumference.
    solidity: f64,
    /// Airspeed divided by the speed of the strip.
    speed_ratio: T,
    reynolds: T,
}

impl<T: Scalar> Strip<T> {
    /// Prandtl's share of the ideal momentum that the blades reach.
    fn loss(&self, flow_angle: T) -> T {
        let sin = flow_angle.sin();
        let x = self.radius_fraction;
        let edge = |distance: f64| {
            let exponent = T::from(-0.5 * BLADES * distance) / sin;
            exponent.exp().acos() * (2.0 / PI)
        };
        edge((1.0 - x) / x) * edge((x - HUB) / HUB)
    }

    /// Force coefficients along the axis and around it.
    fn forces(&self, polar: &Polar, flow_angle: T) -> (T, T) {
        let [lift, drag] = polar.at(self.twist - flow_angle, self.reynolds);
        let (sin, cos) = flow_angle.sin_cos();
        (lift * cos - drag * sin, lift * sin + drag * cos)
    }

    /// Zero at the flow angle where blade forces and momentum agree. It is below
    /// zero for a flow angle near 0 and above zero at 90 degrees.
    fn residual(&self, polar: &Polar, flow_angle: T) -> T {
        let (sin, cos) = flow_angle.sin_cos();
        let (axial, around) = self.forces(polar, flow_angle);
        self.loss(flow_angle) * sin * 4.0 * (sin - self.speed_ratio * cos)
            - (axial + self.speed_ratio * around) * self.solidity
    }

    fn real(&self) -> Strip<f64> {
        Strip {
            radius_fraction: self.radius_fraction,
            twist: self.twist.re(),
            solidity: self.solidity,
            speed_ratio: self.speed_ratio.re(),
            reynolds: self.reynolds.re(),
        }
    }

    /// The root is found on plain numbers. One Newton step in `T` then gives it
    /// the gradient that the residual implies.
    fn flow_angle(&self, polar: &Polar) -> Option<T> {
        let plain = self.real();
        let root = bracketed_root(|angle| plain.residual(polar, angle), 1e-6, FRAC_PI_2)?;
        let (_, slope) = first_derivative(
            |angle: Dual64| {
                let strip = Strip {
                    radius_fraction: plain.radius_fraction,
                    twist: Dual64::from(plain.twist),
                    solidity: plain.solidity,
                    speed_ratio: Dual64::from(plain.speed_ratio),
                    reynolds: Dual64::from(plain.reynolds),
                };
                strip.residual(polar, angle)
            },
            root,
        );
        let angle = T::from(root);
        Some(angle - self.residual(polar, angle) / slope)
    }
}

/// Regula falsi with the Illinois change, between a negative and a positive end.
fn bracketed_root(f: impl Fn(f64) -> f64, mut low: f64, mut high: f64) -> Option<f64> {
    let (mut at_low, mut at_high) = (f(low), f(high));
    if !(at_low < 0.0 && at_high > 0.0) {
        return None;
    }
    let mut root = high;
    for _ in 0..100 {
        let next = (low * at_high - high * at_low) / (at_high - at_low);
        let moved = (next - root).abs();
        root = next;
        let value = f(root);
        if value == 0.0 || moved < 1e-12 || high - low < 1e-12 {
            break;
        }
        if value < 0.0 {
            (low, at_low) = (root, value);
            at_high *= 0.5;
        } else {
            (high, at_high) = (root, value);
            at_low *= 0.5;
        }
    }
    Some(root)
}

/// Thrust in newtons and shaft torque in newton metres of one propeller.
///
/// `shaft_speed` is in radians per second.
pub(super) fn loads<T: Scalar>(
    polar: &Polar,
    geometry: &BladeGeometry,
    twist: Twist<T>,
    diameter: T,
    air: Air,
    airspeed: T,
    shaft_speed: T,
) -> Result<(T, T), PowerError> {
    let radius = diameter * 0.5;
    let mut thrust = T::from(0.0);
    let mut torque = T::from(0.0);
    let (mut all, mut untrusted) = (0.0, 0.0);
    for i in 0..STRIPS {
        // Strips get narrower towards the tip, where the loads change fastest.
        let along = FRAC_PI_2 * (i as f64 + 0.5) / STRIPS as f64;
        let fraction = HUB + (1.0 - HUB) * along.sin();
        let width = radius * ((1.0 - HUB) * along.cos() * FRAC_PI_2 / STRIPS as f64);
        let (chord_over_radius, measured) = geometry.at(fraction);
        let distance = radius * fraction;
        let chord = radius * chord_over_radius;
        let sweep = shaft_speed * distance;
        let onset = (airspeed * airspeed + sweep * sweep).sqrt();
        let strip = Strip {
            radius_fraction: fraction,
            twist: match twist {
                Twist::ConstantPitch(ratio) => (ratio / (PI * fraction)).atan(),
                Twist::Measured => T::from(measured),
            },
            solidity: BLADES * chord_over_radius / (2.0 * PI * fraction),
            speed_ratio: airspeed / sweep,
            reynolds: onset * chord * (air.density / air.viscosity),
        };
        let angle = strip.flow_angle(polar).ok_or(PowerError::NoFlowAngle {
            airspeed: airspeed.re(),
            shaft_speed: shaft_speed.re(),
        })?;
        let (axial, around) = strip.forces(polar, angle);
        let reach = strip.loss(angle) * angle.sin() * 4.0;
        let speed = sweep * reach / (reach * angle.cos() + around * strip.solidity);
        let load = speed * speed * chord * width * (0.5 * BLADES * air.density);
        thrust += load * axial;
        torque += load * around * distance;

        let share = (load * axial).re().abs();
        all += share;
        if !polar.trusts((strip.twist - angle).re(), strip.reynolds.re()) {
            untrusted += share;
        }
    }
    if untrusted > UNTRUSTED_SHARE * all {
        return Err(PowerError::OutsidePolar {
            share: untrusted / all,
            airspeed: airspeed.re(),
            shaft_speed: shaft_speed.re(),
        });
    }
    Ok((thrust, torque))
}
