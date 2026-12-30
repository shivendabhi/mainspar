//! The outside of the body, and what fits inside it.

use std::f64::consts::TAU;

use super::boom::Axis;
use super::{PartsError, Shape, along_x, misfit};
use crate::design::Body;
use crate::parts::loft::{Edge, Point};
use crate::sizing::{Brief, SizingError};
use crate::structure::{BodyConstruction, BodySizes};

/// What the walls take from the inside of the body.
#[derive(Debug, Clone, Copy)]
pub(super) enum Walls {
    /// Thickness of an oval shell.
    Shell(f64),
    Truss(Sticks),
}

/// The square sticks of a truss, by the length of a side.
#[derive(Debug, Clone, Copy)]
pub(super) struct Sticks {
    pub longeron: f64,
    /// Of the posts and diagonals in the walls at the two sides.
    pub upright: f64,
    /// Of those in the walls at the top and the bottom.
    pub level: f64,
    pub density: f64,
    /// Greatest distance from post to post.
    pub bay: f64,
}

impl Sticks {
    /// From the outside of the body to the free space between its two sides.
    pub fn beside(&self) -> f64 {
        self.longeron.max(self.upright)
    }
}

impl Walls {
    pub fn new(
        brief: &Brief,
        construction: &BodyConstruction,
        sizes: &BodySizes<f64>,
    ) -> Result<Self, PartsError> {
        if let (Some(truss), Some(sizes)) = (&construction.truss, &sizes.truss) {
            return Ok(Self::Truss(Sticks {
                longeron: sizes.longeron_area.sqrt(),
                upright: sizes.upright_web_area.sqrt(),
                level: sizes.level_web_area.sqrt(),
                density: truss.density,
                bay: truss.bay,
            }));
        }
        let density = brief.properties.get("carbon_laminate.density");
        let density = density.map_err(SizingError::from)?;
        Ok(Self::Shell(construction.shell.areal_mass / density))
    }

    /// From the top of the body to the free space in its middle.
    pub fn top(self) -> f64 {
        match self {
            Self::Shell(wall) => wall,
            Self::Truss(sticks) => sticks.level,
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
    body: Body<f64>,
    /// Height of the middle of the section at the rear end. The boom can lift or lower it.
    rear: f64,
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
        if let Walls::Truss(sticks) = walls {
            let end = 0.5 * body.nose.end.min(body.cone.end);
            // Posts that are all wider than a longeron would meet where two walls do.
            let clash = sticks.upright.min(sticks.level) > sticks.longeron;
            if clash || end * body.width.min(body.height) <= sticks.beside().max(sticks.level) {
                return Err(misfit("body", "truss", 0.0));
            }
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
            body: *body,
            rear,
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
        [self.body.width, self.body.height].map(|size| 0.5 * size * self.scale(x))
    }

    pub fn middle(&self, x: f64) -> f64 {
        let [.., cone, end] = self.stations;
        let middle = self.top - 0.5 * self.body.height;
        middle + ((x - cone) / (end - cone)).max(0.0) * (self.rear - middle)
    }

    /// The middle of the section at `x`.
    pub fn centre(&self, x: f64) -> [f64; 3] {
        [x, 0.0, self.middle(x)]
    }

    /// Both ends and the stations between them. The outside is straight from each to the next.
    pub fn cuts(&self, [from, to]: [f64; 2]) -> Vec<f64> {
        let between = self.stations.into_iter().filter(|&x| x > from && x < to);
        [from].into_iter().chain(between).chain([to]).collect()
    }

    /// A solid that follows the outside from one end to the other. `loops` takes half of the
    /// width and of the height, and the height of the middle.
    pub fn solid(&self, ends: [f64; 2], loops: impl Fn([f64; 2], f64) -> Vec<Vec<Edge>>) -> Shape {
        along_x(&self.cuts(ends), |x| loops(self.half(x), self.middle(x)))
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
                Walls::Truss(Sticks {
                    longeron,
                    upright,
                    level,
                    ..
                }) => {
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
