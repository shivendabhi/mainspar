//! The mission and the airfoils that the unit tests share.

#[path = "../examples/common/mod.rs"]
mod common;

use std::f64::consts::PI;

use bora::Point2;

use crate::aero::Airfoil;
use crate::sizing::Models;

pub(crate) use common::brief;

pub(crate) fn models() -> Models {
    common::models().unwrap()
}

/// An airfoil with the thickness of a NACA airfoil, from the trailing edge over the top. `camber`
/// gives the height of its camber line, and each side has `count` points besides the nose.
pub(crate) fn outline(count: i32, thickness: f64, camber: impl Fn(f64) -> f64) -> Vec<Point2> {
    (-count..=count)
        .map(|i| {
            let x = 0.5 * (1.0 - (f64::from(i) * PI / f64::from(count)).cos());
            let half = thickness * Airfoil::generic().half_thickness(x);
            [x, camber(x) + if i <= 0 { half } else { -half }]
        })
        .collect()
}

/// A camber line of two parabolas that meet at `peak`, as NACA airfoils have it.
pub(crate) fn two_parabolas(camber: f64, peak: f64) -> impl Fn(f64) -> f64 {
    move |x| {
        let from_peak = (x - peak) / if x < peak { peak } else { 1.0 - peak };
        camber * (1.0 - from_peak * from_peak)
    }
}
