//! A table of lift and drag for the one blade airfoil.
//!
//! Calling Bora inside the blade solve is too slow, so the table is filled once.
//! Between the table points a Catmull-Rom cubic is used in angle and in the
//! logarithm of the Reynolds number, so both curves have continuous slopes.
//!
//! Bora fills each Reynolds column over the unbroken run of angles around 4
//! degrees where it is confident, at most from -10 to 20 degrees. Beyond the run
//! the Viterna and Corrigan method takes over: a flat plate curve that starts at
//! the last point of the run (NASA TM-83096, 1982). The blade solve can then use
//! any angle. Angles outside the run are not trusted.

use crate::Scalar;
use crate::aero::{AeroError, Airfoil, Flap, Section, Sections};

/// Camber of the one section for the whole blade, divided by chord.
///
/// APC states that its Thin Electric blades run from the Eppler E63 airfoil inboard to one like
/// the Clark Y at the tip (apcprop.com/?p=231). Their cambers are about 5.3% and 3.5%, and this
/// is a round number between them.
const CAMBER: f64 = 0.04;
/// The mean of the two thicknesses, 4.3% and 11.7%.
const THICKNESS: f64 = 0.08;

/// Angles run from -90 to 90 degrees in steps of 1 degree.
const ANGLES: usize = 181;
const FIRST_ANGLE: f64 = -90.0;
/// Reynolds numbers grow by the square root of two from one column to the next.
const COLUMNS: usize = 13;
const FIRST_REYNOLDS: f64 = 2e4;
/// Angles that Bora may fill, in degrees.
const BORA_ANGLES: (i32, i32) = (-10, 20);
/// Drag of a flat plate across the flow. Viterna gives `1.11 + 0.018 * AR`, and
/// the aspect ratio of one blade is about 10.
const PLATE_DRAG: f64 = 1.29;

#[derive(Debug, Clone)]
pub(super) struct Polar {
    columns: Vec<Column>,
}

#[derive(Debug, Clone)]
struct Column {
    /// Lift and drag at each angle.
    points: Vec<[f64; 2]>,
    /// First and last angle that Bora filled, in degrees.
    trusted: (f64, f64),
}

impl Polar {
    pub fn new() -> Result<Self, AeroError> {
        let sections = Sections::new()?;
        let blade = Airfoil::generic().section(CAMBER, THICKNESS, Flap::Up);
        let columns = (0..COLUMNS)
            .map(|j| {
                Column::new(
                    &sections,
                    &blade,
                    FIRST_REYNOLDS * 2f64.powf(j as f64 / 2.0),
                )
            })
            .collect::<Result<_, _>>()?;
        Ok(Self { columns })
    }

    /// Lift and drag coefficient at an angle of attack in radians.
    pub fn at<T: Scalar>(&self, angle: T, reynolds: T) -> [T; 2] {
        let row = angle * 180.0 / std::f64::consts::PI - FIRST_ANGLE;
        let column = column_at(reynolds);
        let (i, along_angle) = stencil(row, ANGLES);
        let (j, along_reynolds) = stencil(column, COLUMNS);
        let mut result = [T::from(0.0); 2];
        for (j, across) in j.into_iter().zip(along_reynolds) {
            for (i, along) in i.into_iter().zip(along_angle) {
                let weight = along * across;
                for (sum, value) in result.iter_mut().zip(self.columns[j].points[i]) {
                    *sum += weight * value;
                }
            }
        }
        result
    }

    /// Whether Bora stands behind the table at this angle, in radians, and
    /// Reynolds number.
    pub fn trusts(&self, angle: f64, reynolds: f64) -> bool {
        let column = column_at(reynolds);
        if !(0.0..=(COLUMNS - 1) as f64).contains(&column) {
            return false;
        }
        [column.floor(), column.ceil()].into_iter().all(|j| {
            let (low, high) = self.columns[j as usize].trusted;
            (low..=high).contains(&angle.to_degrees())
        })
    }
}

/// Where a Reynolds number lies between the columns.
fn column_at<T: Scalar>(reynolds: T) -> T {
    (reynolds / FIRST_REYNOLDS).ln() / (0.5 * 2f64.ln())
}

/// The four table points around a position counted in steps, and their weights.
/// A position outside the table takes the value at its end.
fn stencil<T: Scalar>(position: T, length: usize) -> ([usize; 4], [T; 4]) {
    let last = (length - 1) as f64;
    let position = if position.re() < 0.0 {
        T::from(0.0)
    } else if position.re() > last {
        T::from(last)
    } else {
        position
    };
    let start = (position.re() as usize).min(length - 2);
    let t = position - start as f64;
    let (t2, t3) = (t * t, t * t * t);
    let weights = [
        (t2 * 2.0 - t3 - t) * 0.5,
        (t3 * 3.0 - t2 * 5.0 + 2.0) * 0.5,
        (t2 * 4.0 - t3 * 3.0 + t) * 0.5,
        (t3 - t2) * 0.5,
    ];
    let index = [
        start.saturating_sub(1),
        start,
        start + 1,
        (start + 2).min(length - 1),
    ];
    (index, weights)
}

impl Column {
    fn new(sections: &Sections, blade: &Section<f64>, reynolds: f64) -> Result<Self, AeroError> {
        let bora = |degrees: i32| {
            sections
                .at_angle(blade, reynolds, f64::from(degrees))
                .ok()
                .map(|flow| [flow.lift, flow.drag])
        };
        const INSIDE: i32 = 4;
        let inside = sections.at_angle(blade, reynolds, f64::from(INSIDE))?;
        let start = [inside.lift, inside.drag];
        let mut run = std::collections::VecDeque::from([start]);
        let (mut low, mut high) = (INSIDE, INSIDE);
        while low > BORA_ANGLES.0 {
            let Some(point) = bora(low - 1) else { break };
            run.push_front(point);
            low -= 1;
        }
        while high < BORA_ANGLES.1 {
            let Some(point) = bora(high + 1) else { break };
            run.push_back(point);
            high += 1;
        }
        let points = (0..ANGLES)
            .map(|i| {
                let degrees = FIRST_ANGLE as i32 + i as i32;
                if degrees < low {
                    viterna(degrees, low, run[0])
                } else if degrees > high {
                    viterna(degrees, high, run[run.len() - 1])
                } else {
                    run[(degrees - low) as usize]
                }
            })
            .collect();
        Ok(Self {
            points,
            trusted: (f64::from(low), f64::from(high)),
        })
    }
}

/// The flat plate curve that passes through `end`, at the angle `from` in degrees.
fn viterna(degrees: i32, from: i32, end: [f64; 2]) -> [f64; 2] {
    let (sin, cos) = f64::from(from).to_radians().sin_cos();
    let lift_factor = (end[0] - PLATE_DRAG * sin * cos) * sin / (cos * cos);
    let drag_factor = (end[1] - PLATE_DRAG * sin * sin) / cos;
    let (s, c) = f64::from(degrees).to_radians().sin_cos();
    [
        PLATE_DRAG * s * c + lift_factor * c * c / s,
        PLATE_DRAG * s * s + drag_factor * c.abs(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_is_smooth_and_joins_the_plate_curve() {
        let polar = Polar::new().unwrap();
        for reynolds in [3e4, 8e4, 3e5] {
            for tenth in -300..300 {
                let angle = (f64::from(tenth) / 10.0 + 0.05).to_radians();
                let step = 1e-7;
                let slope = |a: f64| {
                    let above = polar.at(a + step, reynolds);
                    let below = polar.at(a - step, reynolds);
                    (above[0] - below[0]) / (2.0 * step)
                };
                // No jump in slope between points 0.001 degrees apart.
                let gap = 0.001f64.to_radians();
                assert!((slope(angle + gap) - slope(angle)).abs() < 0.05);
            }
        }
        let plate = viterna(20, 20, [1.3, 0.2]);
        assert!((plate[0] - 1.3).abs() < 1e-12 && (plate[1] - 0.2).abs() < 1e-12);
    }
}
