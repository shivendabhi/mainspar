//! Solids that run in straight lines from one section to the next.

use std::f64::consts::FRAC_PI_2;

pub(super) type Point = [f64; 2];

/// One smooth edge of a section, from its first point to its last.
///
/// These are the control points of a cubic B-spline with two knots at each joint. Two edges
/// with as many points can be blended point by point, and so can the curves.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Edge(pub Vec<Point>);

impl Edge {
    /// A smooth curve through at least three points at equal steps of some parameter.
    pub fn through(points: &[Point]) -> Self {
        let last = points.len() - 1;
        let slope = |i: usize| -> Point {
            [0, 1].map(|k| {
                let p = |i: usize| points[i][k];
                match i {
                    0 => 0.5 * (4.0 * p(1) - 3.0 * p(0) - p(2)),
                    i if i == last => 0.5 * (3.0 * p(i) - 4.0 * p(i - 1) + p(i - 2)),
                    i => 0.5 * (p(i + 1) - p(i - 1)),
                }
            })
        };
        let beside = |i: usize, share: f64| -> Point {
            let slope = slope(i);
            [0, 1].map(|k| points[i][k] + share * slope[k])
        };
        let mut control = vec![points[0]];
        for i in 0..last {
            control.extend([beside(i, 1.0 / 3.0), beside(i + 1, -1.0 / 3.0)]);
        }
        control.push(points[last]);
        Self(control)
    }

    pub fn line(from: Point, to: Point) -> Self {
        let part = |share: f64| [0, 1].map(|k| from[k] + share * (to[k] - from[k]));
        Self(vec![from, part(1.0 / 3.0), part(2.0 / 3.0), to])
    }

    pub fn reversed(mut self) -> Self {
        self.0.reverse();
        self
    }

    pub fn moved(&self, by: impl Fn(Point) -> Point) -> Self {
        Self(self.0.iter().map(|&point| by(point)).collect())
    }

    pub fn start(&self) -> Point {
        self.0[0]
    }

    pub fn end(&self) -> Point {
        self.0[self.0.len() - 1]
    }

    pub fn is_line(&self) -> bool {
        self.0.len() == 4
    }

    /// Integral along the edge of `f` of a point and the step to the next one.
    fn integral(&self, f: impl Fn(Point, Point) -> f64) -> f64 {
        /// Gauss points and weights from 0 to 1, exact up to the ninth power.
        const GAUSS: [[f64; 2]; 5] = [
            [0.046910077030668, 0.118463442528095],
            [0.230765344947158, 0.239314335249683],
            [0.5, 0.284444444444444],
            [0.769234655052842, 0.239314335249683],
            [0.953089922969332, 0.118463442528095],
        ];
        let mut total = 0.0;
        for piece in 0..self.pieces() {
            for [t, weight] in GAUSS {
                let (place, step) = self.at(piece, t);
                total += weight * f(place, step);
            }
        }
        total
    }

    pub fn pieces(&self) -> usize {
        self.0.len() / 2 - 1
    }

    /// Point at a share `t` of one piece, and its derivative.
    pub fn at(&self, piece: usize, t: f64) -> (Point, Point) {
        let control = &self.0;
        let joint = |i: usize| match i {
            0 => self.start(),
            i if i == self.pieces() => self.end(),
            i => mean(control[2 * i], control[2 * i + 1]),
        };
        let inner = [control[2 * piece + 1], control[2 * piece + 2]];
        let bezier = [joint(piece), inner[0], inner[1], joint(piece + 1)];
        let sum = |factors: [f64; 4]| -> Point {
            [0, 1].map(|k| (0..4).map(|j| factors[j] * bezier[j][k]).sum())
        };
        let s = 1.0 - t;
        let place = sum([s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t]);
        let step = sum([
            -3.0 * s * s,
            3.0 * s * (s - 2.0 * t),
            3.0 * t * (2.0 * s - t),
            3.0 * t * t,
        ]);
        (place, step)
    }
}

fn mean(a: Point, b: Point) -> Point {
    [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]
}

/// Joins edges to a loop, with a line across each gap.
pub(super) fn closed(edges: Vec<Edge>) -> Vec<Edge> {
    let mut all: Vec<Edge> = Vec::new();
    let first = edges[0].start();
    for edge in edges {
        if let Some(last) = all.last().map(Edge::end) {
            all.extend(gap(last, edge.start()));
        }
        all.push(edge);
    }
    all.extend(gap(all[all.len() - 1].end(), first));
    all
}

fn gap(from: Point, to: Point) -> Option<Edge> {
    /// In metres.
    const TOUCHING: f64 = 1e-9;
    let distance = (to[0] - from[0]).hypot(to[1] - from[1]);
    (distance > TOUCHING).then(|| Edge::line(from, to))
}

/// A loop of straight edges through corners that are given in either turn.
pub(super) fn polygon(corners: &[Point]) -> Vec<Edge> {
    let next = |i: usize| corners[(i + 1) % corners.len()];
    let turn: f64 = (0..corners.len())
        .map(|i| corners[i][0] * next(i)[1] - next(i)[0] * corners[i][1])
        .sum();
    let edges = (0..corners.len()).map(|i| Edge::line(corners[i], next(i)));
    if turn > 0.0 {
        edges.collect()
    } else {
        hole(edges.collect())
    }
}

pub(super) fn rectangle([x, z]: Point, [half_width, half_height]: [f64; 2]) -> Vec<Edge> {
    let (low, high) = (z - half_height, z + half_height);
    let (left, right) = (x - half_width, x + half_width);
    polygon(&[[left, low], [right, low], [right, high], [left, high]])
}

pub(super) fn ellipse([x, z]: Point, [half_width, half_height]: [f64; 2]) -> Vec<Edge> {
    /// Enough for an area within 0.1%.
    const PIECES: u32 = 10;
    (0..4)
        .map(|quarter| {
            let points: Vec<_> = (0..=PIECES)
                .map(|i| {
                    let turns = f64::from(quarter) + f64::from(i) / f64::from(PIECES);
                    let (sin, cos) = (turns * FRAC_PI_2).sin_cos();
                    [x + half_width * cos, z + half_height * sin]
                })
                .collect();
            Edge::through(&points)
        })
        .collect()
}

/// A loop turned around, so that it bounds a hole.
pub(super) fn hole(edges: Vec<Edge>) -> Vec<Edge> {
    edges.into_iter().rev().map(Edge::reversed).collect()
}

/// A solid with the same section from `from` to `to`, in the frame of [`Frame::along`].
pub(super) fn bar(from: [f64; 3], to: [f64; 3], loops: Vec<Vec<Edge>>) -> (Loft, Frame) {
    let length = norm(minus(to, from));
    let ends = [0.0, length].map(|y| Section {
        y,
        loops: loops.clone(),
    });
    (Loft(ends.to_vec()), Frame::along(from, to))
}

/// A flat piece with straight edges. `corners` lie in one plane, and the piece is moved from
/// there by `depth`, which leads out of that plane.
pub(super) fn slab(corners: &[[f64; 3]], depth: [f64; 3]) -> (Loft, Frame) {
    let origin = corners[0];
    let along = unit(minus(corners[1], origin));
    let normal = unit(cross(along, minus(corners[corners.len() - 1], origin)));
    let out = if dot(normal, depth) > 0.0 { 1.0 } else { -1.0 };
    let normal = normal.map(|value| out * value);
    let across = cross(along, normal);
    let section = |moved: [f64; 3]| {
        let own = |corner: &[f64; 3]| {
            let from = std::array::from_fn(|i| corner[i] + moved[i] - origin[i]);
            [dot(from, along), dot(from, across)]
        };
        let corners: Vec<_> = corners.iter().map(own).collect();
        Section {
            y: dot(moved, normal),
            loops: vec![polygon(&corners)],
        }
    };
    let frame = Frame {
        origin,
        axes: [along, normal, across],
    };
    (Loft(vec![section([0.0; 3]), section(depth)]), frame)
}

pub(super) fn minus(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}

pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

pub(super) fn unit(a: [f64; 3]) -> [f64; 3] {
    let length = norm(a);
    a.map(|value| value / length)
}

/// A cut through a solid at one place `y` along it. Points are x aft and
/// z up.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Section {
    pub y: f64,
    /// Closed loops with the solid on their left. The first is the outside, and the others are
    /// holes.
    pub loops: Vec<Vec<Edge>>,
}

impl Section {
    /// Area, and the integrals of x and z over it.
    pub fn moments(&self) -> [f64; 3] {
        let edges = || self.loops.iter().flatten();
        [
            edges().map(|edge| edge.integral(|p, d| p[0] * d[1])).sum(),
            edges()
                .map(|edge| edge.integral(|p, d| 0.5 * p[0] * p[0] * d[1]))
                .sum(),
            edges()
                .map(|edge| edge.integral(|p, d| -0.5 * p[1] * p[1] * d[0]))
                .sum(),
        ]
    }

    /// The section of a solid at a share of the way to `other`.
    pub fn between(&self, other: &Self, share: f64) -> Self {
        let part = |a: f64, b: f64| a + share * (b - a);
        let point = |(a, b): (&Point, &Point)| [part(a[0], b[0]), part(a[1], b[1])];
        let edge = |(a, b): (&Edge, &Edge)| Edge(a.0.iter().zip(&b.0).map(point).collect());
        let loops = self.loops.iter().zip(&other.loops);
        Self {
            y: part(self.y, other.y),
            loops: loops
                .map(|(a, b)| a.iter().zip(b).map(edge).collect())
                .collect(),
        }
    }
}

/// Where the own coordinates of a solid lie in those of the aircraft: turned, then moved.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Frame {
    origin: [f64; 3],
    /// Where the own x, y, and z point. Each constructor gives a rotation, never a mirror image.
    axes: [[f64; 3]; 3],
}

impl Frame {
    pub const LEVEL: Self = Self {
        origin: [0.0; 3],
        axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    };

    /// Moved by `out` along y, turned about x by `angle`, which takes y towards z, and then
    /// raised by `height`.
    pub fn rolled(height: f64, angle: f64, out: f64) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self {
            origin: [0.0, out * cos, out * sin + height],
            axes: [[1.0, 0.0, 0.0], [0.0, cos, sin], [0.0, -sin, cos]],
        }
    }

    /// Own y points from `from` to `to`, and own z as near to z as it can be, or to x for an
    /// upright line.
    pub fn along(from: [f64; 3], to: [f64; 3]) -> Self {
        let y = unit(minus(to, from));
        let up = if y[2].abs() < 1.0 - 1e-9 {
            [0.0, 0.0, 1.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        let lean = dot(up, y);
        let z = unit(std::array::from_fn(|i| up[i] - lean * y[i]));
        Self {
            origin: from,
            axes: [cross(y, z), y, z],
        }
    }

    pub fn point(&self, at: [f64; 3]) -> [f64; 3] {
        // Sums would lose the sign of a zero, which a CAD file shows.
        if *self == Self::LEVEL {
            return at;
        }
        let turned = self.turn(at);
        std::array::from_fn(|i| self.origin[i] + turned[i])
    }

    pub fn turn(&self, direction: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| (0..3).map(|j| self.axes[j][i] * direction[j]).sum())
    }
}

/// A solid through sections with the same loops and edges, in the order of `y`.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Loft(pub Vec<Section>);

impl Loft {
    /// The section at `y`, where the solid reaches it.
    pub fn at(&self, y: f64) -> Option<Section> {
        let mut pairs = self.0.windows(2);
        let pair = pairs.find(|pair| pair[0].y <= y && y <= pair[1].y)?;
        Some(pair[0].between(&pair[1], (y - pair[0].y) / (pair[1].y - pair[0].y)))
    }

    /// Volume, and the centre of gravity as x, y, z.
    pub fn volume(&self) -> (f64, [f64; 3]) {
        let mut sums = [0.0; 4];
        for pair in self.0.windows(2) {
            // Simpson's rule is exact here. Points move in straight lines, so the area changes
            // with the square of the distance, and the other integrals with its cube.
            let width = (pair[1].y - pair[0].y) / 6.0;
            for (section, weight) in [
                (&pair[0], 1.0),
                (&pair[0].between(&pair[1], 0.5), 4.0),
                (&pair[1], 1.0),
            ] {
                let [area, x, z] = section.moments();
                for (sum, value) in sums.iter_mut().zip([area, x, area * section.y, z]) {
                    *sum += width * weight * value;
                }
            }
        }
        let [volume, x, y, z] = sums;
        (volume, [x / volume, y / volume, z / volume])
    }

    /// The same solid on the other side of `y` = 0.
    pub fn mirrored(&self) -> Self {
        let sections = self.0.iter().rev().cloned();
        Self(
            sections
                .map(|section| Section {
                    y: -section.y,
                    ..section
                })
                .collect(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(y: f64, side: f64) -> Section {
        let corners = [[0.0, 0.0], [side, 0.0], [side, side], [0.0, side]];
        let edges = (0..4).map(|i| Edge::line(corners[i], corners[(i + 1) % 4]));
        Section {
            y,
            loops: vec![edges.collect()],
        }
    }

    /// A pyramid of height 3 on a square of side 2, without its upper half.
    #[test]
    fn a_cut_pyramid_has_its_exact_volume_and_centre() {
        let (volume, centre) = Loft(vec![square(0.0, 2.0), square(1.5, 1.0)]).volume();
        assert!((volume - 3.5).abs() < 1e-12, "{volume}");
        // Of the whole, 4 at 0.75, less the tip, 0.5 at 1.875.
        assert!((centre[1] - (4.0 * 0.75 - 0.5 * 1.875) / 3.5).abs() < 1e-12);
        let (left, other) = Loft(vec![square(0.0, 2.0), square(1.5, 1.0)])
            .mirrored()
            .volume();
        assert!((left - volume).abs() < 1e-12 && (other[1] + centre[1]).abs() < 1e-12);
    }

    #[test]
    fn a_rolled_frame_turns_and_moves_without_a_mirror_image() {
        let frame = Frame::rolled(0.3, 0.6, 0.2);
        let [x, y, z] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| frame.turn(e));
        let across: [f64; 3] = std::array::from_fn(|i| {
            x[(i + 1) % 3] * y[(i + 2) % 3] - x[(i + 2) % 3] * y[(i + 1) % 3]
        });
        assert!(across.iter().zip(z).all(|(a, b)| (a - b).abs() < 1e-12));
        // y points right and up.
        let [_, right, up] = frame.point([0.0; 3]);
        assert!((right - 0.2 * 0.6_f64.cos()).abs() < 1e-12);
        assert!((up - 0.3 - 0.2 * 0.6_f64.sin()).abs() < 1e-12);
    }

    /// Along the body, upright, and at a slant.
    #[test]
    fn a_bar_lies_on_its_line_without_a_mirror_image() {
        let from = [1.0, 2.0, 3.0];
        for to in [[2.0, 2.0, 3.0], [1.0, 2.0, 1.0], [1.5, 2.4, 3.3]] {
            let (solid, frame) = bar(from, to, vec![rectangle([0.01, 0.02], [0.03, 0.04])]);
            let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| frame.turn(e));
            assert!(
                norm(minus(cross(axes[0], axes[1]), axes[2])) < 1e-12,
                "{to:?}"
            );
            assert!(axes.iter().all(|axis| (norm(*axis) - 1.0).abs() < 1e-12));
            let length = norm(minus(to, from));
            assert!(norm(minus(frame.point([0.0, length, 0.0]), to)) < 1e-12);
            let (volume, centre) = solid.volume();
            assert!((volume - 0.06 * 0.08 * length).abs() < 1e-12, "{volume}");
            assert!((centre[0] - 0.01).abs() < 1e-12 && (centre[2] - 0.02).abs() < 1e-12);
        }
        // For a level bar, z stays up, and own x points left of the way along it.
        let level = Frame::along([0.0; 3], [1.0, 0.0, 0.0]);
        assert_eq!(level.turn([0.0, 0.0, 1.0]), [0.0, 0.0, 1.0]);
        assert_eq!(level.turn([1.0, 0.0, 0.0]), [0.0, -1.0, 0.0]);
    }

    /// A wall that leans, pushed in along y.
    #[test]
    fn a_slab_goes_from_its_corners_by_its_depth() {
        let corners = [
            [0.0, 0.1, 0.0],
            [1.0, 0.3, 0.0],
            [1.0, 0.3, 0.5],
            [0.0, 0.1, 0.5],
        ];
        let (solid, frame) = slab(&corners, [0.0, -0.01, 0.0]);
        let (volume, centre) = solid.volume();
        assert!((volume - 1.0 * 0.5 * 0.01).abs() < 1e-12, "{volume}");
        let [x, y, z] = frame.point(centre);
        assert!((x - 0.5).abs() < 1e-12 && (y - 0.195).abs() < 1e-12 && (z - 0.25).abs() < 1e-12);
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| frame.turn(e));
        assert!(norm(minus(cross(axes[0], axes[1]), axes[2])) < 1e-12);
    }

    #[test]
    fn loops_have_their_areas_and_holes_take_away() {
        let area = |loops| Section { y: 0.0, loops }.moments()[0];
        let oval = area(vec![ellipse([0.3, 0.2], [0.05, 0.02])]);
        assert!(
            (oval / (std::f64::consts::PI * 0.001) - 1.0).abs() < 1e-3,
            "{oval}"
        );
        let corners = [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]];
        assert!((area(vec![polygon(&corners)]) - 1.0).abs() < 1e-12);
        let framed = area(vec![
            polygon(&corners),
            hole(rectangle([0.5, 0.5], [0.2, 0.1])),
        ]);
        assert!((framed - 0.92).abs() < 1e-12, "{framed}");
    }

    #[test]
    fn a_smooth_edge_follows_a_circle() {
        let points: Vec<_> = (0..=40)
            .map(|i| (f64::from(i) * std::f64::consts::PI / 40.0).sin_cos())
            .map(|(sin, cos)| [cos, sin])
            .collect();
        let half = closed(vec![Edge::through(&points)]);
        let [area, x, z] = Section {
            y: 0.0,
            loops: vec![half],
        }
        .moments();
        assert!((area - std::f64::consts::FRAC_PI_2).abs() < 1e-5, "{area}");
        assert!(x.abs() < 1e-9 && (z - 2.0 / 3.0).abs() < 1e-5, "{x} {z}");
    }
}
