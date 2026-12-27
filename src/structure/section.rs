//! Hollow beam sections.

use std::f64::consts::PI;

use crate::Scalar;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TubeShape {
    Round,
    Square,
}

impl TubeShape {
    /// Area of a solid section divided by its width squared.
    fn area_factor(self) -> f64 {
        match self {
            Self::Round => PI / 4.0,
            Self::Square => 1.0,
        }
    }

    /// Second moment of a solid section divided by its width to the fourth.
    fn inertia_factor(self) -> f64 {
        match self {
            Self::Round => PI / 64.0,
            Self::Square => 1.0 / 12.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tube<T> {
    pub shape: TubeShape,
    pub outer: T,
    pub wall: T,
}

impl<T: Scalar> Tube<T> {
    /// The thinnest wall that gives `inertia`. `None` when a solid bar is too small.
    pub fn with_inertia(shape: TubeShape, outer: T, inertia: T) -> Option<Self> {
        let inner_fourth = outer.powi(4) - inertia / shape.inertia_factor();
        if inner_fourth <= 0.0 {
            return None;
        }
        let wall = (outer - inner_fourth.sqrt().sqrt()) * 0.5;
        Some(Self { shape, outer, wall })
    }

    fn inner(&self) -> T {
        self.outer - self.wall * 2.0
    }

    pub fn area(&self) -> T {
        (self.outer.powi(2) - self.inner().powi(2)) * self.shape.area_factor()
    }

    pub fn inertia(&self) -> T {
        (self.outer.powi(4) - self.inner().powi(4)) * self.shape.inertia_factor()
    }

    pub fn bending_stress(&self, moment: T) -> T {
        moment * self.outer * 0.5 / self.inertia()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_tube_matches_hand_calculation() {
        // 16 mm outside, 14 mm inside: A = 47.12 mm2, I = 1331.25 mm4.
        // 10 N m gives 10 * 0.008 / 1331.25e-12 = 60.09 MPa.
        let tube = Tube {
            shape: TubeShape::Round,
            outer: 0.016_f64,
            wall: 0.001,
        };
        assert!((tube.area() - 47.12e-6).abs() < 0.01e-6);
        assert!((tube.inertia() - 1331.25e-12).abs() < 0.01e-12);
        assert!((tube.bending_stress(10.0) - 60.09e6).abs() < 0.01e6);
    }

    #[test]
    fn square_tube_wall_comes_back_from_its_inertia() {
        // 20 mm outside, 16 mm inside: I = (160000 - 65536) / 12 = 7872 mm4.
        let tube = Tube::with_inertia(TubeShape::Square, 0.020_f64, 7872e-12).unwrap();
        assert!((tube.wall - 0.002).abs() < 1e-9);
    }

    #[test]
    fn a_solid_bar_can_be_too_small() {
        assert_eq!(Tube::with_inertia(TubeShape::Square, 0.01, 1e-9), None);
    }
}
