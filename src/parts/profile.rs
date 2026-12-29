//! The outline of the wing at one distance from the root, and what lies inside it.

use std::f64::consts::PI;

use super::loft::{Edge, Point};
use crate::aero::Airfoil;

/// Which side of the airfoil.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Side {
    Upper,
    Lower,
}

impl Side {
    /// Two places from front to rear, in the order in which the outline passes them on its way
    /// from the trailing edge over the top.
    pub fn around(self, [front, rear]: [f64; 2]) -> [f64; 2] {
        match self {
            Self::Upper => [rear, front],
            Self::Lower => [front, rear],
        }
    }
}

/// An airfoil of one chord, in metres, with its leading edge at zero.
#[derive(Debug, Clone, Copy)]
pub(super) struct Profile<'a> {
    pub airfoil: &'a Airfoil,
    pub chord: f64,
    pub camber: f64,
    pub thickness_ratio: f64,
    /// Where it is thickest, behind the leading edge.
    pub thickest: f64,
}

impl Profile<'_> {
    /// Point at a parameter from -1 at the trailing edge over the nose at 0 to 1, moved inwards
    /// by `inset`.
    fn point(&self, u: f64, inset: f64) -> Point {
        const STEP: f64 = 1e-5;
        if inset == 0.0 {
            return self.outside(u);
        }
        let (before, after) = (
            self.outside((u - STEP).max(-1.0)),
            self.outside((u + STEP).min(1.0)),
        );
        let [dx, dz] = [after[0] - before[0], after[1] - before[1]];
        let length = dx.hypot(dz);
        let [x, z] = self.outside(u);
        [x - inset * dz / length, z + inset * dx / length]
    }

    fn outside(&self, u: f64) -> Point {
        /// A thinner trailing edge grows to this, evenly from the nose. It has to hold its shape.
        const LEAST_REAR: f64 = 0.0005;
        let x = 0.5 * (1.0 - (PI * u).cos());
        let sides = |x| self.airfoil.sides(x, self.camber, self.thickness_ratio);
        let rear = sides(1.0);
        let lacking = (LEAST_REAR / self.chord - (rear[0] - rear[1])).max(0.0);
        let [upper, lower] = sides(x);
        let z = if u < 0.0 {
            upper + 0.5 * lacking * x
        } else {
            lower - 0.5 * lacking * x
        };
        [self.chord * x, self.chord * z]
    }

    /// The parameter where a side, moved inwards, is `x` behind the nose.
    fn parameter(&self, side: Side, x: f64, inset: f64) -> f64 {
        let sign = match side {
            Side::Upper => -1.0,
            Side::Lower => 1.0,
        };
        let behind = |u: f64| self.point(sign * u, inset)[0] > x;
        sign * bisect(0.0, 1.0, behind)
    }

    /// Height between both sides, moved inwards.
    pub fn height(&self, x: f64, inset: f64) -> f64 {
        let at = |side| self.point(self.parameter(side, x, inset), inset)[1];
        at(Side::Upper) - at(Side::Lower)
    }

    /// A side from one `x` to another, moved inwards.
    pub fn side(&self, side: Side, [from, to]: [f64; 2], inset: f64) -> Edge {
        let [from, to] = [from, to].map(|x| self.parameter(side, x, inset));
        self.curve([from, to], inset)
    }

    /// The outside from `x` on the upper side to the nose, and from there to `x` on the lower
    /// side.
    pub fn around_nose(&self, x: f64) -> [Edge; 2] {
        let upper = self.parameter(Side::Upper, x, 0.0);
        let lower = self.parameter(Side::Lower, x, 0.0);
        [[upper, 0.0], [0.0, lower]].map(|ends| self.curve(ends, 0.0))
    }

    fn curve(&self, [from, to]: [f64; 2], inset: f64) -> Edge {
        /// A skin of 0.12 mm needs this many to be even.
        const PIECES: u32 = 20;
        let points: Vec<_> = (0..=PIECES)
            .map(|i| from + (to - from) * f64::from(i) / f64::from(PIECES))
            .map(|u| self.point(u, inset))
            .collect();
        Edge::through(&points)
    }

    /// Front and rear end of the space inside that is at least `least` high. `None` when it is
    /// too thin everywhere.
    pub fn inside(&self, inset: f64, least: f64) -> Option<[f64; 2]> {
        let middle = self.thickest;
        let fits = |x: f64| self.height(x, inset) >= least;
        fits(middle).then(|| {
            let front = bisect(inset, middle, fits);
            [front, bisect(middle, self.chord - inset, |x| !fits(x))]
        })
    }
}

/// Where `past` turns from false to true, between `low` and `high`. `high` when it never does.
pub(super) fn bisect(mut low: f64, mut high: f64, past: impl Fn(f64) -> bool) -> f64 {
    /// Halves one metre to a nanometre.
    const ROUNDS: usize = 30;
    for _ in 0..ROUNDS {
        let middle = 0.5 * (low + high);
        if past(middle) {
            high = middle;
        } else {
            low = middle;
        }
    }
    high
}
