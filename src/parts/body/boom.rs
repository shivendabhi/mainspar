//! The boom that carries the tail.

use super::hull::circle;
use super::{Fuselage, PartsError, along_x, misfit};
use crate::design::Design;
use crate::parts::Part;
use crate::parts::loft::{Point, ellipse, hole};

/// Thickness of one layer that a thicker wall adds to the stock tube.
const LAYER: f64 = 0.00012;
/// Length of the boom behind the tail quarter chord, divided by the root chord of the tail.
const UNDER_TAIL: f64 = 0.75;

/// The straight line in the middle of the boom, between x and z at its two ends.
#[derive(Debug, Clone, Copy)]
pub(super) struct Axis {
    pub front: Point,
    pub rear: Point,
}

impl Axis {
    /// The tail sits on the rear end. The boom leaves the body below `ceiling`, so that of a
    /// high tail climbs. `None` without a boom.
    pub fn of_boom(design: &Design<f64>, ceiling: f64) -> Option<Self> {
        let boom = design.body.boom?;
        let tail = &design.tail.surface;
        let quarter = design.wing.x + design.tail.arm;
        let half_root = 0.5 * tail.thickness_ratio * tail.root_chord;
        let under_tail = design.tail.height - 0.5 * boom.rear_diameter - half_root;
        let leaving = under_tail.min(ceiling - 0.5 * boom.front_diameter);
        let mut axis = Self {
            front: [design.body.length, leaving],
            rear: [quarter + UNDER_TAIL * tail.root_chord, under_tail],
        };
        let front = quarter - boom.length;
        axis.front = [front, axis.height(front)];
        Some(axis)
    }

    pub fn height(&self, x: f64) -> f64 {
        let ([from, low], [to, high]) = (self.front, self.rear);
        low + (x - from) / (to - from) * (high - low)
    }
}

impl Fuselage<'_> {
    /// Where the front end of the boom is, or the rear end of a body without one.
    pub(super) fn boom_start(&self) -> f64 {
        self.boom.map_or(self.hull.length(), |axis| axis.front[0])
    }

    /// A tube of whole layers, with at least the `needed` wall. It tapers from its front to the
    /// quarter chord of the tail, and is straight under the tail.
    pub(super) fn boom(&self, axis: Axis, needed: f64) -> Result<Part, PartsError> {
        let (construction, hull) = (&self.construction, &self.hull);
        let design = &self.aircraft.design;
        let boom = design.body.boom.expect("the design has a boom");
        assert_eq!(boom.count, 1, "sizing makes one boom");
        let quarter = design.wing.x + design.tail.arm;
        let [front, end] = [axis.front[0], axis.rear[0]];
        if front <= 0.0 || front >= hull.length() {
            return Err(misfit("body", "boom", front));
        }
        let stock = construction.boom.minimum_wall;
        // A wall that rounding puts a hair above a whole number of layers gets no layer more.
        let layers = ((needed - stock) / LAYER - 1e-6).ceil().max(0.0);
        let wall = stock + layers * LAYER;
        let radius = |x: f64| {
            let share = ((x - front) / boom.length).min(1.0);
            0.5 * (boom.front_diameter + share * (boom.rear_diameter - boom.front_diameter))
        };
        if wall >= radius(quarter) {
            return Err(misfit("body", "boom", quarter));
        }
        for x in hull.cuts([front, hull.length()]) {
            if !hull.holds(x, &circle([0.0, axis.height(x)], radius(x))) {
                return Err(misfit("body", "boom", x));
            }
        }
        // Its ends are upright, so that the front lies flat against the bulkhead.
        let (solid, frame) = along_x(&[front, quarter, end], |x| {
            let at = [0.0, axis.height(x)];
            let inside = ellipse(at, [radius(x) - wall; 2]);
            vec![ellipse(at, [radius(x); 2]), hole(inside)]
        });
        let density = construction.boom.laminate.density;
        Ok(Part::new(
            "boom".to_owned(),
            "boom".to_owned(),
            density,
            solid,
            frame,
        ))
    }
}
