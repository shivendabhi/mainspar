//! A box of four longerons with posts and diagonals, and its plates.

use super::hull::Sticks;
use super::{Fuselage, Part, PartsError, Shape, along_x, misfit};
use crate::parts::loft::{Point, polygon, rectangle, slab};
use crate::structure::PlateSize;

/// A length of the body that a post or a plate takes. Bays lie between them.
struct Station {
    from: f64,
    to: f64,
    posts: bool,
}

/// One side of the box. A place on it has a distance along the body and one across the side.
#[derive(Clone, Copy)]
struct Side {
    name: &'static str,
    /// The axis that points out of the side, 1 for y and 2 for z. The other one runs across it.
    axis: usize,
    /// Whether the side lies up or down that axis.
    out: f64,
}

const SIDES: [Side; 4] = [
    side("right", 1, 1.0),
    side("left", 1, -1.0),
    side("upper", 2, 1.0),
    side("lower", 2, -1.0),
];

const fn side(name: &'static str, axis: usize, out: f64) -> Side {
    Side { name, axis, out }
}

impl Fuselage<'_> {
    /// Where the rear ends of the firewall and of the bulkhead are. The boom starts behind the
    /// bulkhead.
    fn rears(&self) -> [f64; 2] {
        [self.hull.stations[1], self.boom_start()]
    }

    /// Height of the top of the floor under the straight part of a wood body.
    pub(super) fn floor_top(&self, level: f64) -> f64 {
        self.plate("floor").thickness + level + self.hull.bottom()
    }

    /// The firewall, the bulkhead, the mounts of the wing and of the gear, and the floor.
    pub(super) fn plates(&self, sticks: Sticks) -> Result<Vec<Part>, PartsError> {
        let hull = &self.hull;
        let mut parts = Vec::new();
        let line = "firewall and bulkhead";
        let thickness = self.plate(line).thickness;
        let rears = self.rears();
        for (name, rear) in ["body firewall", "body bulkhead"].into_iter().zip(rears) {
            // The whole outline, less the corners where the longerons pass.
            let solid = hull.solid([rear - thickness, rear], |[width, height], at| {
                let (step, low, high) = (sticks.longeron, at - height, at + height);
                let inner = width - step;
                vec![polygon(&[
                    [-inner, low],
                    [inner, low],
                    [inner, low + step],
                    [width, low + step],
                    [width, high - step],
                    [inner, high - step],
                    [inner, high],
                    [-inner, high],
                    [-inner, high - step],
                    [-width, high - step],
                    [-width, low + step],
                    [-inner, low + step],
                ])]
            });
            parts.push(self.cut_from(line, name, solid));
        }

        // Flush in the top wall between the upper longerons, and outside under the body.
        let line = "wing and gear mounts";
        let beside = sticks.beside();
        let [wing, gear] = self.sizes.mounts;
        let above = hull.solid(self.wing_mount, |[width, height], at| {
            let z = at + height - 0.5 * wing;
            vec![rectangle([0.0, z], [width - beside, 0.5 * wing])]
        });
        parts.push(self.cut_from(line, "body wing mount", above));
        let bottom = hull.cuts(self.wing_mount).into_iter();
        let bottom = bottom.map(|x| hull.middle(x) - hull.half(x)[1]);
        let z = bottom.fold(f64::MAX, f64::min) - 0.5 * gear;
        let half_width = 0.5 * self.aircraft.design.body.width;
        let below = along_x(&self.wing_mount, |_| {
            vec![rectangle([0.0, z], [half_width, 0.5 * gear])]
        });
        parts.push(self.cut_from(line, "body gear mount", below));

        // On the bottom posts, between the bottom longerons.
        let plate = self.plate("floor");
        let PlateSize::Floor(share) = plate.size else {
            unreachable!("the floor has the size of a floor");
        };
        let nose = hull.stations[1];
        let end = nose + share * hull.length();
        // A sheet stays flat, so it ends where the bottom starts to rise.
        let end = end.min(hull.stations[2]).min(rears[1] - thickness);
        if end <= nose {
            return Err(misfit("body", "floor", nose));
        }
        let half = 0.5 * plate.thickness;
        let floor = hull.solid([nose, end], |[width, height], at| {
            let z = at - height + sticks.level + half;
            vec![rectangle([0.0, z], [width - beside, half])]
        });
        parts.push(self.cut_from("floor", "body floor", floor));
        Ok(parts)
    }

    /// Longerons at the corners, bent where the nose and the cone start. Posts at the end of
    /// every bay, and a diagonal in every bay, on all four sides.
    pub(super) fn truss(&self, sticks: Sticks) -> Vec<Part> {
        let hull = &self.hull;
        let Sticks {
            longeron, density, ..
        } = sticks;
        let mut parts = Vec::new();
        for (height, up) in [("upper", 1.0), ("lower", -1.0)] {
            for (hand, left) in [("right", -1.0), ("left", 1.0)] {
                let half = 0.5 * longeron;
                let solid = hull.solid([0.0, hull.length()], |[width, tall], middle| {
                    let at = [left * (width - half), middle + up * (tall - half)];
                    vec![rectangle(at, [half; 2])]
                });
                let name = format!("body {hand} {height} longeron");
                parts.push(self.part(name, "longerons", density, solid));
            }
        }
        let line = "posts and diagonals";
        for side in SIDES {
            let web = [sticks.upright, sticks.level][side.axis - 1];
            // Places along the body and across the side.
            let across = |x: f64| self.between_longerons(side, x, longeron);
            // The free length of a bay runs from the farthest point that a station has reached.
            let mut reached: f64 = 0.0;
            for (index, station) in self.stations(side, web, sticks.bay).iter().enumerate() {
                let bay = [reached, station.from];
                let [[low, _], [_, high]] = bay.map(across);
                if let Some(corners) = diagonal(bay, [low, high], web) {
                    let solid = self.on_side(side, &corners, web);
                    let name = format!("body {} diagonal {index}", side.name);
                    parts.push(self.part(name, line, density, solid));
                }
                if station.posts {
                    let [[low, high], [far_low, far_high]] = [station.from, station.to].map(across);
                    let corners = [
                        [station.from, low],
                        [station.to, far_low],
                        [station.to, far_high],
                        [station.from, high],
                    ];
                    let solid = self.on_side(side, &corners, web);
                    let name = format!("body {} post {index}", side.name);
                    parts.push(self.part(name, line, density, solid));
                }
                reached = reached.max(station.to);
            }
        }
        parts
    }

    /// The ends of the bays from front to rear. Each of the nose, the straight part, and the
    /// cone has a whole number of bays. A plate takes the place of the posts that it meets.
    fn stations(&self, side: Side, web: f64, bay: f64) -> Vec<Station> {
        let thickness = self.plate("firewall and bulkhead").thickness;
        let across = self.rears().map(|rear| [rear - thickness, rear]);
        // The wing mount is part of the upper wall.
        let upper = side.axis == 2 && side.out > 0.0;
        let mount = upper.then_some(self.wing_mount);
        let plates: Vec<_> = across.into_iter().chain(mount).collect();
        // Each stretch has posts at both of its ends, so no diagonal crosses a bend.
        let posts = self.hull.stations.windows(2).flat_map(|stretch| {
            let span = stretch[1] - stretch[0];
            let bays = (span / bay - 1e-9).ceil().max(1.0);
            (0..=bays as usize).map(move |i| {
                let from = stretch[0] + (span - web) * i as f64 / bays;
                Station {
                    from,
                    to: from + web,
                    posts: true,
                }
            })
        });
        let mut stations: Vec<_> = posts
            .filter(|post| {
                let meets = |&[from, to]: &[f64; 2]| post.from < to && from < post.to;
                !plates.iter().any(meets)
            })
            .collect();
        stations.extend(plates.iter().map(|&[from, to]| Station {
            from,
            to,
            posts: false,
        }));
        stations.sort_by(|a, b| a.from.total_cmp(&b.from));
        stations
    }

    /// The free space across a side at `x`, from the longeron to the longeron.
    fn between_longerons(&self, side: Side, x: f64, longeron: f64) -> Point {
        let across = 3 - side.axis;
        let reach = self.hull.half(x)[across - 1] - longeron;
        [-reach, reach].map(|own| self.hull.centre(x)[across] + own)
    }

    /// A flat piece of a side, flush with the outside.
    fn on_side(&self, side: Side, corners: &[Point], thickness: f64) -> Shape {
        let place = |&[x, across]: &Point| {
            let mut point = self.hull.centre(x);
            point[side.axis] += side.out * self.hull.half(x)[side.axis - 1];
            point[3 - side.axis] = across;
            point
        };
        let corners: Vec<_> = corners.iter().map(place).collect();
        let mut inwards = [0.0; 3];
        inwards[side.axis] = -side.out * thickness;
        slab(&corners, inwards)
    }
}

/// A strip of `width` that rises from the lower front corner of a bay to the upper rear one, with
/// ends as upright as the posts. `None` where the bay has no room for it.
fn diagonal([from, to]: [f64; 2], [low, high]: [f64; 2], width: f64) -> Option<[Point; 4]> {
    let (run, rise) = (to - from, high - low);
    if run <= width || rise <= width {
        return None;
    }
    // Height of the upright end, which is the width divided by the cosine of the slope.
    let share = (width / run).powi(2);
    let root = (share * (rise * rise + run * run * (1.0 - share))).sqrt();
    let cut = (root - share * rise) / (1.0 - share);
    Some([[from, low], [to, high - cut], [to, high], [from, low + cut]])
}
