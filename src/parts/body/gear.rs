//! Two wheels on flat struts under the wing, and a small wheel under the boom.

use std::f64::consts::SQRT_2;

use super::hull::Walls;
use super::{Fuselage, Part, PartsError, Shape, misfit};
use crate::design::{TAIL_WHEEL, WHEEL_WIDTH};
use crate::parts::loft::{Frame, Loft, Section, ellipse, slab};
use crate::structure::LANDING_GEAR;

/// Width of a strut along the flow, divided by its thickness across it.
const STRUT_CHORD: f64 = 6.0;

impl Fuselage<'_> {
    /// No parts for an aircraft without landing gear.
    pub(super) fn gear(&self) -> Result<Vec<Part>, PartsError> {
        let design = &self.aircraft.design;
        let Some(gear) = design.landing_gear else {
            return Ok(Vec::new());
        };
        let takeoff_mass = self.aircraft.flown.takeoff_mass;
        let diameter = gear.wheel_diameter(takeoff_mass);
        let thickness = gear.strut_thickness(takeoff_mass);
        let ground = self.hull.bottom() - gear.height;
        // How far to the side the strut reaches, for its length and its height.
        let drop = gear.height - 0.5 * diameter;
        let reach = (gear.strut_length(takeoff_mass).powi(2) - drop * drop).sqrt();
        let start = self.strut_foot();

        let mut pieces = Vec::new();
        for (hand, side) in [("right", 1.0), ("left", -1.0)] {
            // Beside the body, for a wheel that reaches higher than its bottom.
            let out = (start[1] + reach).max(0.5 * design.body.width);
            let axle = [start[0], side * out, ground + 0.5 * diameter];
            if drop <= 0.0 || axle[2] >= start[2] {
                return Err(misfit(LANDING_GEAR, "strut", start[0]));
            }
            // Both ends are upright, against the edge of the body and the inside of the wheel.
            let slope = (start[2] - axle[2]) / (out - start[1]);
            let tall = thickness * slope.hypot(1.0);
            let half_chord = 0.5 * STRUT_CHORD * thickness;
            let corners = [
                [side * start[1], start[2] - tall],
                [side * out, axle[2] - tall],
                [side * out, axle[2]],
                [side * start[1], start[2]],
            ];
            let corners = corners.map(|[y, z]| [start[0] - half_chord, y, z]);
            let strut = slab(&corners, [2.0 * half_chord, 0.0, 0.0]);
            pieces.push((format!("{hand} gear strut"), strut));
            let middle = [axle[0], axle[1] + side * half_width(diameter), axle[2]];
            pieces.push((format!("{hand} wheel"), wheel(middle, diameter)));
        }
        pieces.extend(self.tail_wheel(ground, TAIL_WHEEL * diameter, thickness)?);

        let items = &self.aircraft.masses.items;
        let listed = items.iter().filter(|item| item.name.0 == LANDING_GEAR);
        let mass: f64 = listed.map(|item| item.mass).sum();
        let total: f64 = pieces.iter().map(|(_, (solid, _))| solid.volume().0).sum();
        let pieces = pieces.into_iter().map(|(name, (solid, frame))| {
            let line = LANDING_GEAR.to_owned();
            Part::new(name, line, mass / total, solid, frame)
        });
        Ok(pieces.collect())
    }

    /// Where the right strut meets the body, at the wing.
    fn strut_foot(&self) -> [f64; 3] {
        let (hull, x) = (&self.hull, self.aircraft.design.wing.x);
        let ([width, height], middle) = (hull.half(x), hull.middle(x));
        match hull.walls {
            // Halfway around from the side to the bottom of the oval.
            Walls::Shell(_) => [x, width / SQRT_2, middle - height / SQRT_2],
            // The edge of the plate under the body.
            Walls::Truss(_) => [x, width, middle - height - self.sizes.mounts[1]],
        }
    }

    fn tail_wheel(
        &self,
        ground: f64,
        diameter: f64,
        thickness: f64,
    ) -> Result<Vec<(String, Shape)>, PartsError> {
        let (Some(boom), Some(axis)) = (self.aircraft.design.body.boom, self.boom) else {
            return Ok(Vec::new());
        };
        let x = axis.rear[0] - 0.5 * diameter;
        let top = axis.height(x) - 0.5 * boom.rear_diameter;
        if ground + diameter >= top {
            return Err(misfit(LANDING_GEAR, "tail strut", x));
        }
        let corners = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]];
        let corners = corners.map(|[aft, right]| [x + aft * thickness, right * thickness, top]);
        let strut = slab(&corners, [0.0, 0.0, ground + diameter - top]);
        let wheel = wheel([x, 0.0, ground + 0.5 * diameter], diameter);
        Ok(vec![
            ("tail gear strut".to_owned(), strut),
            ("tail wheel".to_owned(), wheel),
        ])
    }
}

fn half_width(diameter: f64) -> f64 {
    0.5 * WHEEL_WIDTH * diameter
}

/// A cylinder around the axle.
fn wheel([x, y, z]: [f64; 3], diameter: f64) -> Shape {
    let faces = [-1.0, 1.0].map(|side| Section {
        y: y + side * half_width(diameter),
        loops: vec![ellipse([x, z], [0.5 * diameter; 2])],
    });
    (Loft(faces.to_vec()), Frame::LEVEL)
}
