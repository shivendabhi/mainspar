//! The boom that carries the tail.

use super::hull::{Walls, circle};
use super::{Fuselage, PartsError, misfit};
use crate::design::Design;
use crate::parts::Part;
use crate::parts::loft::{Frame, Loft, Section, ellipse, hole};
use crate::structure::needed_boom_wall;

/// Thickness of one layer that a thicker wall adds to the stock tube.
const LAYER: f64 = 0.00012;
/// Length of the boom behind the tail quarter chord, divided by the root chord of the tail.
const UNDER_TAIL: f64 = 0.75;

/// Height of the level axis of the boom. The tail sits on the boom. The front of the boom stays
/// below the top of the body.
pub(super) fn axis(design: &Design<f64>, walls: &Walls) -> f64 {
    let boom = design.body.boom.expect("the design has a boom");
    let tail = &design.tail.surface;
    let half_root = 0.5 * tail.thickness_ratio * tail.root_chord;
    let under_tail = design.tail.height - 0.5 * boom.rear_diameter - half_root;
    under_tail.min(-walls.top() - 0.5 * boom.front_diameter)
}

impl Fuselage<'_> {
    /// Where the front end of the boom is, or the rear end of a body without one.
    pub(super) fn boom_start(&self) -> f64 {
        let design = &self.aircraft.design;
        let quarter = design.wing.x + design.tail.arm;
        let boom = design.body.boom;
        boom.map_or(self.hull.length(), |boom| quarter - boom.length)
    }

    /// Where the rear end of the boom is.
    pub(super) fn boom_end(&self) -> f64 {
        let design = &self.aircraft.design;
        design.wing.x + design.tail.arm + UNDER_TAIL * design.tail.surface.root_chord
    }

    /// A tube that tapers from its front to the tail quarter chord, and is straight under the
    /// tail.
    pub(super) fn boom(&self, height: f64) -> Result<Part, PartsError> {
        let (brief, construction, hull) = (self.brief, &self.construction, &self.hull);
        let (design, flown) = (&self.aircraft.design, &self.aircraft.flown);
        let boom = design.body.boom.expect("the design has a boom");
        assert_eq!(boom.count, 1, "sizing makes one boom");
        let quarter = design.wing.x + design.tail.arm;
        let front = self.boom_start();
        let end = self.boom_end();
        if front <= 0.0 || front >= hull.length() {
            return Err(misfit("body", "boom", front));
        }
        let loads = brief.rules.loads(&brief.mission, flown.airspeed);
        let needed = needed_boom_wall(design, construction, &loads, flown.takeoff_mass)
            .expect("the design has a boom");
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
        for x in hull.cuts(front, hull.length()) {
            if !hull.holds(x, &circle([0.0, height], radius(x))) {
                return Err(misfit("body", "boom", x));
            }
        }
        let section = |x: f64| {
            let outside = ellipse([0.0; 2], [radius(x); 2]);
            let inside = ellipse([0.0; 2], [radius(x) - wall; 2]);
            Section {
                y: x - front,
                loops: vec![outside, hole(inside)],
            }
        };
        let solid = Loft([front, quarter, end].map(section).to_vec());
        let frame = Frame::along([front, 0.0, height], [end, 0.0, height]);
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
