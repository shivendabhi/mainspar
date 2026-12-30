//! What describes an aircraft: the concept, and the dimensions of its parts.

use std::f64::consts::PI;
use std::sync::Arc;

use serde::{Deserialize, Serialize};

use crate::Scalar;
use crate::aero::Airfoil;
use crate::loads::smaller;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
pub enum Lift {
    /// A wing without flaps.
    #[default]
    Plain,
    /// Plain flaps on the inner part of the wing, lowered to fly slowly.
    Flapped,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
pub enum Motors {
    /// In the nose.
    #[default]
    One,
    /// On the wing.
    Two,
}

impl Motors {
    pub fn count(self) -> f64 {
        match self {
            Self::One => 1.0,
            Self::Two => 2.0,
        }
    }
}

#[derive(
    Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize, Serialize,
)]
#[serde(rename_all = "kebab-case")]
pub enum TailShape {
    /// A horizontal tail and a fin.
    #[default]
    Conventional,
    Vee,
}

/// One kind of aircraft. The default has a plain wing, one motor, and a conventional tail.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize)]
pub struct Concept {
    pub lift: Lift,
    pub motors: Motors,
    pub tail: TailShape,
}

/// The continuous choices.
///
/// Positions are measured from the nose: x aft, y to the right, z up.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Design<T> {
    pub wing: Wing<T>,
    pub tail: Tail<T>,
    pub body: Body<T>,
    pub landing_gear: Option<LandingGear<T>>,
    pub power: Power<T>,
}

/// A straight-tapered lifting surface, from tip to tip.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Surface<T> {
    pub span: T,
    pub root_chord: T,
    pub tip_chord: T,
    /// Airfoil thickness divided by chord.
    pub thickness_ratio: T,
}

impl<T: Scalar> Surface<T> {
    pub fn mean_chord(&self) -> T {
        (self.root_chord + self.tip_chord) * 0.5
    }

    pub fn area(&self) -> T {
        self.span * self.mean_chord()
    }

    /// Change of the lift coefficient with the angle of attack, for each radian. Helmbold's
    /// formula for wings that are much longer than their chord.
    pub fn lift_slope(&self) -> T {
        let aspect_ratio = self.span / self.mean_chord();
        aspect_ratio * 2.0 * PI / (aspect_ratio + 2.0)
    }

    /// Chord at a fraction of the semispan, from 0 at the root to 1 at the tip.
    pub fn chord_at(&self, fraction: f64) -> T {
        self.root_chord + (self.tip_chord - self.root_chord) * fraction
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Wing<T> {
    pub surface: Surface<T>,
    pub airfoil: Arc<Airfoil>,
    /// Position of the quarter chord, which is straight across the span.
    pub x: T,
    /// Height of the airfoil's camber line, divided by chord.
    pub camber: T,
    /// Angle by which the tip points down from the root, in radians.
    pub washout: T,
    /// Thickness of the skin, all layers together.
    pub skin: T,
}

/// A tail with one lifting surface and at most one fin. The aerodynamics, the structure, and
/// the limits of the tail read only this, and take no account of the [`TailShape`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Tail<T> {
    /// The surface that trims the aircraft. Its span is measured along its halves.
    pub surface: Surface<T>,
    /// Angle by which each half of `surface` rises towards its tip, in radians.
    pub dihedral: T,
    /// An upright surface, whose span is its height above the body.
    pub fin: Option<Surface<T>>,
    /// Distance from the wing quarter chord to the tail quarter chord.
    pub arm: T,
    /// Height of the root of `surface` above the wing.
    pub height: T,
}

impl<T: Scalar> Tail<T> {
    /// Area of the level tail that turns the aircraft as much. The cosine counts twice,
    /// once because the lift of a half leans and once because the half meets less of a
    /// change in angle of attack (Purser and Campbell, NACA Report 823, 1945).
    pub fn level_area(&self) -> T {
        self.surface.area() * self.dihedral.cos().powi(2)
    }

    /// Area that a pull on both halves acts on, as its upward part.
    pub fn lifting_area(&self) -> T {
        self.surface.area() * self.dihedral.cos()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Body<T> {
    pub length: T,
    /// Of the straight part, like the height.
    pub width: T,
    pub height: T,
    pub nose: Taper<T>,
    pub cone: Taper<T>,
    /// A separate tube that carries the tail.
    pub boom: Option<Boom<T>>,
}

/// An end of the body, where its width and height shrink in straight lines.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Taper<T> {
    pub length: T,
    /// Width and height at the end of the body, divided by those of the straight part.
    pub end: T,
}

impl<T: Scalar> Taper<T> {
    /// How much shorter a straight body with the same outside surface is.
    fn lost_length(&self) -> T {
        (-self.end + 1.0) * self.length * 0.5
    }
}

impl<T: Scalar> Body<T> {
    /// Width and height at `x`, divided by those of the straight part.
    pub(crate) fn size_at(&self, x: T) -> T {
        let size = |taper: &Taper<T>, from_end: T| {
            let share = smaller(from_end / taper.length, T::from(1.0));
            taper.end + (-taper.end + 1.0) * share
        };
        smaller(size(&self.nose, x), size(&self.cone, self.length - x))
    }

    /// Average perimeter divided by the largest one.
    pub(crate) fn mean_perimeter(&self) -> T {
        -(self.nose.lost_length() + self.cone.lost_length()) / self.length + 1.0
    }

    /// Average section area divided by the largest one.
    pub(crate) fn mean_section(&self) -> T {
        let lost = |taper: &Taper<T>| {
            let mean = (taper.end * taper.end + taper.end + 1.0) / 3.0;
            (-mean + 1.0) * taper.length
        };
        -(lost(&self.nose) + lost(&self.cone)) / self.length + 1.0
    }

    /// Distance of the centre of the outside surface from the nose.
    pub(crate) fn surface_centre(&self) -> T {
        // What a taper lacks is a triangle, whose centre is a third of the way from the end.
        let (nose, cone) = (self.nose.lost_length(), self.cone.lost_length());
        let moment = self.length * self.length * 0.5
            - nose * self.nose.length / 3.0
            - cone * (self.length - self.cone.length / 3.0);
        moment / (self.length - nose - cone)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Boom<T> {
    /// Booms that share the tail load equally.
    pub count: u32,
    pub length: T,
    pub front_diameter: T,
    pub rear_diameter: T,
}

/// Width of a wheel divided by its diameter.
pub(crate) const WHEEL_WIDTH: f64 = 0.3;
/// Diameter of the tail wheel divided by that of a main wheel.
pub(crate) const TAIL_WHEEL: f64 = 0.5;

/// Two wheels on flat struts under the wing, and a small wheel under the tail. The wheels and
/// the struts grow with the mass that they carry.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct LandingGear<T> {
    /// From the ground to the bottom of the body.
    pub height: T,
}

impl<T: Scalar> LandingGear<T> {
    /// Of a main wheel. Common model wheels are 65 mm at 2 kg and 100 mm at 8 kg.
    pub fn wheel_diameter(&self, takeoff_mass: T) -> T {
        takeoff_mass.powf(1.0 / 3.0) * 0.05
    }

    /// Of a strut, across the flow.
    pub fn strut_thickness(&self, takeoff_mass: T) -> T {
        self.wheel_diameter(takeoff_mass) / 16.0
    }

    /// From the body to the middle of a main wheel.
    pub fn strut_length(&self, takeoff_mass: T) -> T {
        /// Angle between a strut and the vertical, in radians.
        const LEAN: f64 = 0.7;
        (self.height - self.wheel_diameter(takeoff_mass) * 0.5) / LEAN.cos()
    }

    /// Of the three wheels, from the front.
    pub fn wheel_area(&self, takeoff_mass: T) -> T {
        self.wheel_diameter(takeoff_mass).powi(2) * WHEEL_WIDTH * (2.0 + TAIL_WHEEL.powi(2))
    }

    /// Of both struts, from the front.
    pub fn strut_area(&self, takeoff_mass: T) -> T {
        self.strut_length(takeoff_mass) * self.strut_thickness(takeoff_mass) * 2.0
    }
}

/// One battery drives every motor. All motors are the same, and so are all
/// propellers.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Power<T> {
    pub motor: Motor<T>,
    pub propeller: Propeller<T>,
    pub battery: Battery<T>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Motor<T> {
    pub mass: T,
    /// Torque for each ampere, in newton metres. It is also the voltage for each
    /// radian per second of speed.
    pub torque_constant: T,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Propeller<T> {
    pub diameter: T,
    /// Distance that the blade angles would screw forward in one turn.
    pub pitch: T,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Battery<T> {
    pub mass: T,
    /// Voltage of the full pack with no current.
    pub voltage: T,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tapered_surface_area_and_chords() {
        let surface = Surface {
            span: 4.0_f64,
            root_chord: 0.4,
            tip_chord: 0.2,
            thickness_ratio: 0.12,
        };
        assert!((surface.area() - 1.2).abs() < 1e-12);
        assert!((surface.chord_at(0.25) - 0.35).abs() < 1e-12);
    }
}
