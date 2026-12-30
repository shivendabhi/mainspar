//! Mass and bending of a boom that carries the tail.

use std::f64::consts::PI;

use crate::Scalar;
use crate::design::{Boom, Design, Tail};
use crate::loads::{GRAVITY, LoadRequirements, larger};
use crate::mass::MassItem;
use crate::material::Solid;
use crate::structure::Construction;

#[derive(Debug, Clone, PartialEq)]
pub struct BoomConstruction {
    pub laminate: Solid,
    /// Wall where the loads need less.
    pub minimum_wall: f64,
}

/// Angle in radians that a boom bends through at the tail, under the limit load on the
/// tail. It is zero without a boom.
pub fn boom_slope<T: Scalar>(
    design: &Design<T>,
    construction: &Construction,
    requirements: &LoadRequirements<T>,
    takeoff_mass: T,
) -> T {
    let Some(boom) = &design.body.boom else {
        return T::from(0.0);
    };
    let limit = requirements.limit_loads(&design.wing.surface, takeoff_mass);
    end_slope(
        boom,
        &construction.boom,
        limit.tail_pressure * design.tail.lifting_area(),
        requirements.safety_factor,
    )
}

/// Ultimate load on the rear end of a boom. It is the larger of the tail's lift in flight,
/// taken on the larger of the tail and the fin, and the tail's weight times the landing factor.
pub(super) fn tip_load<T: Scalar>(
    tail: &Tail<T>,
    tail_mass: T,
    tail_pressure: T,
    requirements: &LoadRequirements<T>,
) -> T {
    let area = tail.surface.area();
    let area = tail
        .fin
        .as_ref()
        .map_or(area, |fin| larger(area, fin.area()));
    let flight = tail_pressure * area;
    let landing = tail_mass * requirements.landing_factor * GRAVITY;
    larger(flight, landing) * requirements.safety_factor
}

/// Booms in bending from `tip_load`, the ultimate load on their rear end.
pub(super) fn boom_item<T: Scalar>(
    boom: &Boom<T>,
    construction: &BoomConstruction,
    tip_load: T,
    front: T,
) -> MassItem<T> {
    let count = f64::from(boom.count);
    let wall = boom_wall(boom, construction, tip_load);
    let mean_perimeter = (boom.front_diameter + boom.rear_diameter) * 0.5 * PI;
    let areal_mass = wall * construction.laminate.density;
    let mass = mean_perimeter * boom.length * areal_mass * count;
    let position = [front + boom.length * 0.5, T::from(0.0), T::from(0.0)];
    MassItem::calculated("boom", mass, position)
}

/// Angle in radians that the rear end of the booms turns through under `limit_load`.
fn end_slope<T: Scalar>(
    boom: &Boom<T>,
    construction: &BoomConstruction,
    limit_load: T,
    safety_factor: f64,
) -> T {
    let wall = boom_wall(boom, construction, limit_load * safety_factor);
    let mean_radius = (boom.front_diameter + boom.rear_diameter) * 0.25;
    let inertia = mean_radius.powi(3) * wall * PI;
    let load = limit_load / f64::from(boom.count);
    load * boom.length.powi(2) / (inertia * (2.0 * construction.laminate.modulus))
}

/// Wall at the front of each boom, for `tip_load`, the ultimate load on their rear end.
pub(super) fn boom_wall<T: Scalar>(
    boom: &Boom<T>,
    construction: &BoomConstruction,
    tip_load: T,
) -> T {
    let moment = tip_load * boom.length / f64::from(boom.count);
    let front_area = boom.front_diameter.powi(2) * PI * 0.25;
    let required = moment / (front_area * construction.laminate.strength);
    larger(required, T::from(construction.minimum_wall))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boom_wall_carries_the_tail_load() {
        let boom = Boom {
            count: 1,
            length: 1.0_f64,
            front_diameter: 0.04,
            rear_diameter: 0.02,
        };
        let construction = BoomConstruction {
            laminate: Solid {
                density: 1600.0,
                modulus: 50e9,
                strength: 100e6,
            },
            minimum_wall: 0.0,
        };
        // t = 100 N m / (pi * 0.02^2 * 100e6) = 0.796 mm.
        // Mass = pi * 0.03 * 1 * 0.796e-3 * 1600 = 120 g.
        let item = boom_item(&boom, &construction, 100.0, 0.5);
        assert!((item.mass - 0.120).abs() < 1e-4, "{}", item.mass);
        // Two booms each need half the wall, so the mass stays the same.
        let pair = Boom { count: 2, ..boom };
        let item = boom_item(&pair, &construction, 100.0, 0.5);
        assert!((item.mass - 0.120).abs() < 1e-4, "{}", item.mass);
        // The mean radius is 15 mm, so I = pi * 0.015^3 * 0.796e-3 = 8.44e-9 m4, and the
        // slope is (100 N / 1.5) * 1^2 / (2 * 50e9 * 8.44e-9).
        let slope = end_slope(&boom, &construction, 100.0 / 1.5, 1.5);
        assert!((slope - 0.0790).abs() < 1e-4, "{slope}");
        // At the thinnest 1 mm each boom weighs pi * 0.03 * 0.001 * 1600 = 150.8 g.
        let thick = BoomConstruction {
            minimum_wall: 0.001,
            ..construction
        };
        let item = boom_item(&pair, &thick, 100.0, 0.5);
        assert!((item.mass - 0.3016).abs() < 1e-4, "{}", item.mass);
    }
}
