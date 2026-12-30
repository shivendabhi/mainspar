//! Two wheels on flat struts under the wing, and a small wheel under the boom.

use std::f64::consts::SQRT_2;

use super::hull::Walls;
use super::{Fuselage, Part, PartsError, Shape, misfit};
use crate::design::{TAIL_WHEEL, WHEEL_WIDTH};
use crate::parts::loft::{bar, dot, ellipse, minus, rectangle, unit};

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
        let ground = -design.body.height - gear.height;
        // How far to the side the strut reaches, for its length and its height.
        let drop = gear.height - 0.5 * diameter;
        let reach = (gear.strut_length(takeoff_mass).powi(2) - drop * drop).sqrt();
        let (start, normal) = self.strut_foot()?;

        let mut pieces = Vec::new();
        for (hand, side) in [("right", 1.0), ("left", -1.0)] {
            let mirrored = |[x, y, z]: [f64; 3]| [x, side * y, z];
            let start = mirrored(start);
            let axle = [start[0], start[1] + side * reach, ground + 0.5 * diameter];
            if drop <= 0.0 || axle[2] >= start[2] {
                return Err(misfit("landing gear", "strut", start[0]));
            }
            // Both flat ends stop where their corners meet the body and the wheel.
            let along = unit(minus(axle, start));
            let short = |face: [f64; 3]| {
                let cos = dot(along, face);
                0.5 * thickness * (1.0 - cos * cos).sqrt() / cos
            };
            let [top, end] = [short(mirrored(normal)), short([0.0, side, 0.0])];
            let from = std::array::from_fn(|i| start[i] + top * along[i]);
            let to = std::array::from_fn(|i| axle[i] - end * along[i]);
            let loops = rectangle([0.0; 2], [0.5 * STRUT_CHORD * thickness, 0.5 * thickness]);
            pieces.push((format!("{hand} gear strut"), bar(from, to, vec![loops])));
            let out = [axle[0], axle[1] + side * WHEEL_WIDTH * diameter, axle[2]];
            pieces.push((format!("{hand} wheel"), wheel(axle, out, diameter)));
        }
        pieces.extend(self.tail_wheel(ground, TAIL_WHEEL * diameter, thickness)?);

        let items = &self.aircraft.masses.items;
        let listed = items.iter().filter(|item| item.name.0 == "landing gear");
        let mass: f64 = listed.map(|item| item.mass).sum();
        let total: f64 = pieces.iter().map(|(_, (solid, _))| solid.volume().0).sum();
        let pieces = pieces.into_iter().map(|(name, (solid, frame))| {
            let line = "landing gear".to_owned();
            Part::new(name, line, mass / total, solid, frame)
        });
        Ok(pieces.collect())
    }

    /// Where the right strut meets the body, at the wing, and which way the body faces there.
    fn strut_foot(&self) -> Result<([f64; 3], [f64; 3]), PartsError> {
        let (hull, x) = (&self.hull, self.aircraft.design.wing.x);
        let ([width, height], middle) = (hull.half(x), hull.middle(x));
        Ok(match hull.walls {
            // Halfway around from the side to the bottom of the oval.
            Walls::Shell(_) => (
                [x, width / SQRT_2, middle - height / SQRT_2],
                unit([0.0, 1.0 / width, -1.0 / height]),
            ),
            // The edge of the plate under the body.
            Walls::Truss { .. } => {
                let [mount, _] = self.plate("wing and gear mounts", "plywood.density")?;
                ([x, width, middle - height - mount], [0.0, 0.0, -1.0])
            }
        })
    }

    fn tail_wheel(
        &self,
        ground: f64,
        diameter: f64,
        thickness: f64,
    ) -> Result<Vec<(String, Shape)>, PartsError> {
        let (Some(boom), Some(height)) = (self.aircraft.design.body.boom, self.boom_height) else {
            return Ok(Vec::new());
        };
        let x = self.boom_end() - 0.5 * diameter;
        let top = height - 0.5 * boom.rear_diameter;
        if ground + diameter >= top {
            return Err(misfit("landing gear", "tail strut", x));
        }
        let loops = vec![rectangle([0.0; 2], [0.5 * thickness; 2])];
        let strut = bar([x, 0.0, top], [x, 0.0, ground + diameter], loops);
        let half = 0.5 * WHEEL_WIDTH * diameter;
        let axle = ground + 0.5 * diameter;
        let wheel = wheel([x, -half, axle], [x, half, axle], diameter);
        Ok(vec![
            ("tail gear strut".to_owned(), strut),
            ("tail wheel".to_owned(), wheel),
        ])
    }
}

/// A cylinder from one face of a wheel to the other.
fn wheel(from: [f64; 3], to: [f64; 3], diameter: f64) -> Shape {
    bar(from, to, vec![ellipse([0.0; 2], [0.5 * diameter; 2])])
}
