//! The outside of the body, and what fits inside it.

use std::f64::consts::TAU;

use super::boom::Axis;
use super::{PartsError, misfit};
use crate::design::Body;
use crate::parts::loft::Point;
use crate::sizing::{Brief, SizingError};
use crate::structure::{BodyConstruction, BodySizes, CrossSection};

/// What the walls take from the inside of the body.
#[derive(Debug, Clone, Copy)]
pub(super) enum Walls {
    /// Thickness of an oval shell.
    Shell(f64),
    /// Sides of the square longerons, and of the square posts and diagonals of the upright
    /// walls and of the walls at the top and the bottom.
    Truss {
        longeron: f64,
        upright: f64,
        level: f64,
    },
}

impl Walls {
    pub fn new(
        brief: &Brief,
        construction: &BodyConstruction,
        sizes: &BodySizes<f64>,
    ) -> Result<Self, PartsError> {
        Ok(match construction.cross_section {
            CrossSection::Oval => {
                let density = brief.properties.get("carbon_laminate.density");
                let density = density.map_err(SizingError::from)?;
                Self::Shell(construction.shell.areal_mass / density)
            }
            CrossSection::Box => {
                let truss = sizes.truss.expect("a box body has a truss");
                Self::Truss {
                    longeron: truss.longeron_area.sqrt(),
                    upright: truss.upright_web_area.sqrt(),
                    level: truss.level_web_area.sqrt(),
                }
            }
        })
    }

    /// From the top of the body to the free space in its middle.
    pub fn top(self) -> f64 {
        match self {
            Self::Shell(wall) => wall,
            Self::Truss { level, .. } => level,
        }
    }
}

/// The outside of the body. The nose and the cone shrink about a line that is straight in side
/// view. The straight part lies between `bottom` and `top`.
pub(super) struct Hull {
    pub walls: Walls,
    pub top: f64,
    /// The front end, the end of the nose, the start of the cone, and the rear end.
    pub stations: [f64; 4],
    /// Half of the width and of the height of the straight part.
    half: [f64; 2],
    body: Body<f64>,
    /// Height of the middle of the section at each station.
    middles: [f64; 4],
}

impl Hull {
    /// The middle of the rear end follows the boom where it can.
    pub fn new(
        body: &Body<f64>,
        walls: Walls,
        top: f64,
        boom: Option<Axis>,
    ) -> Result<Self, PartsError> {
        let stations = [
            0.0,
            body.nose.length,
            body.length - body.cone.length,
            body.length,
        ];
        if stations[1] >= stations[2] {
            return Err(misfit("body", "straight part", stations[2]));
        }
        let middle = top - 0.5 * body.height;
        let rear = boom.map_or(middle, |boom| {
            let reach = 0.5 * body.cone.end * body.height;
            let height = boom.height(body.length);
            height.clamp(top - body.height + reach, top - reach)
        });
        Ok(Self {
            walls,
            top,
            stations,
            half: [0.5 * body.width, 0.5 * body.height],
            body: *body,
            middles: [middle, middle, middle, rear],
        })
    }

    pub fn length(&self) -> f64 {
        self.stations[3]
    }

    /// Height of the bottom of the straight part.
    pub fn bottom(&self) -> f64 {
        self.top - self.body.height
    }

    /// Scale of the section at `x`, against that of the straight part.
    pub fn scale(&self, x: f64) -> f64 {
        self.body.size_at(x)
    }

    /// Half of the width and of the height at `x`.
    pub fn half(&self, x: f64) -> [f64; 2] {
        self.half.map(|half| half * self.scale(x))
    }

    pub fn middle(&self, x: f64) -> f64 {
        // The station at the end of the stretch that `x` lies in.
        let next = 1 + self.stations[1..3].iter().filter(|&&end| x >= end).count();
        let [from, to] = [self.stations[next - 1], self.stations[next]];
        let share = (x - from) / (to - from);
        self.middles[next - 1] + share * (self.middles[next] - self.middles[next - 1])
    }

    /// `from`, `to`, and the stations between them. The outside is straight from each to the next.
    pub fn cuts(&self, from: f64, to: f64) -> Vec<f64> {
        let between = self.stations.into_iter().filter(|&x| x > from && x < to);
        [from].into_iter().chain(between).chain([to]).collect()
    }

    /// Whether points of y and z lie inside the walls at `x`. In a truss, that is clear of the
    /// posts and diagonals on the sides and of the longerons at the corners.
    pub fn holds(&self, x: f64, points: &[Point]) -> bool {
        const TOUCHING: f64 = 1e-9;
        let ([width, height], middle) = (self.half(x), self.middle(x));
        points.iter().all(|&[y, z]| {
            let [y, z] = [y.abs(), (z - middle).abs()];
            match self.walls {
                Walls::Shell(wall) => {
                    let across = (y / (width - wall)).powi(2);
                    across + (z / (height - wall)).powi(2) < 1.0 + TOUCHING
                }
                Walls::Truss {
                    longeron,
                    upright,
                    level,
                } => {
                    let [beside, under] = [width - longeron, height - longeron];
                    let in_corner = y > beside + TOUCHING && z > under + TOUCHING;
                    y < width - upright + TOUCHING && z < height - level + TOUCHING && !in_corner
                }
            }
        })
    }
}

/// Points around a circle of y and z, close enough to tell whether it fits.
pub(super) fn circle([y, z]: Point, radius: f64) -> Vec<Point> {
    (0..72)
        .map(|i| (TAU * f64::from(i) / 72.0).sin_cos())
        .map(|(sin, cos)| [y + radius * cos, z + radius * sin])
        .collect()
}
