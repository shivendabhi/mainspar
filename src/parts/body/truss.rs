//! A box of four longerons with posts and diagonals, and its plates.

use super::{Fuselage, Part, PartsError, along_x, misfit};
use crate::parts::loft::{Frame, Loft, Point, polygon, rectangle, slab};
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
    /// The side is upright, and the distance across it is z. Otherwise it is y.
    upright: bool,
    /// From the middle of the body to the side, along y or z.
    out: f64,
}

const SIDES: [Side; 4] = [
    side("right", true, 1.0),
    side("left", true, -1.0),
    side("upper", false, 1.0),
    side("lower", false, -1.0),
];

const fn side(name: &'static str, upright: bool, out: f64) -> Side {
    Side { name, upright, out }
}

impl Fuselage<'_> {
    /// Where the rear ends of the firewall and of the bulkhead are. The boom starts behind the
    /// bulkhead.
    fn rears(&self) -> [f64; 2] {
        let design = &self.aircraft.design;
        let quarter = design.wing.x + design.tail.arm;
        let boom = design.body.boom.map(|boom| quarter - boom.length);
        [self.hull.stations[1], boom.unwrap_or(self.hull.length())]
    }

    /// The firewall, the bulkhead, the mounts of the wing and of the gear, and the floor.
    pub(super) fn plates(&self, longeron: f64, web: f64) -> Result<Vec<Part>, PartsError> {
        let (hull, design) = (&self.hull, &self.aircraft.design);
        let mut parts = Vec::new();
        let [thickness, density] = self.plate("firewall and bulkhead", "plywood.density")?;
        let rears = self.rears();
        for (name, rear) in ["firewall", "bulkhead"].into_iter().zip(rears) {
            let places = hull.cuts(rear - thickness, rear);
            // The whole outline, less the corners where the longerons pass.
            let solid = along_x(&places, |x| {
                let ([width, height], at) = (hull.half(x), hull.middle(x));
                let (inner, low) = (width - longeron, at - height);
                let (high, step) = (at + height, longeron);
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
            let line = "firewall and bulkhead";
            parts.push(self.part(format!("body {name}"), line, density, solid));
        }

        // Under the top posts, and outside under the body.
        let line = "wing and gear mounts";
        let [mount, mount_density] = self.plate(line, "plywood.density")?;
        let half_length = 0.5 * design.body.width;
        let [front, rear] = [-1.0, 1.0].map(|side| design.wing.x + side * half_length);
        if front < 0.0 || rear > hull.length() {
            return Err(misfit("body", "mount", design.wing.x));
        }
        let places = hull.cuts(front, rear);
        let least =
            |of: &dyn Fn(f64) -> f64| places.iter().map(|&x| of(x)).fold(f64::MAX, f64::min);
        let top = least(&|x| hull.middle(x) + hull.half(x)[1]) - web;
        let between = least(&|x| hull.half(x)[0]) - longeron;
        let bottom = least(&|x| hull.middle(x) - hull.half(x)[1]);
        if between <= 0.0 {
            return Err(misfit("body", "mount", design.wing.x));
        }
        for (name, z, half_width) in [
            ("wing", top - 0.5 * mount, between),
            ("gear", bottom - 0.5 * mount, half_length),
        ] {
            let solid = along_x(&[front, rear], |_| {
                vec![rectangle([0.0, z], [half_width, 0.5 * mount])]
            });
            parts.push(self.part(format!("body {name} mount"), line, mount_density, solid));
        }

        // On the bottom posts, between the bottom longerons.
        let [floor, floor_density] = self.plate("floor", "balsa.density")?;
        let plates = &self.construction.body.plates;
        let share = plates.iter().find_map(|plate| match plate.size {
            PlateSize::Floor(share) => Some(share),
            _ => None,
        });
        let nose = hull.stations[1];
        let end = nose + share.expect("a truss body has a floor") * hull.length();
        let end = end.min(rears[1] - thickness);
        let places = hull.cuts(nose, end);
        if end <= nose || places.iter().any(|&x| hull.half(x)[0] <= longeron) {
            return Err(misfit("body", "floor", nose));
        }
        let solid = along_x(&places, |x| {
            let [width, height] = hull.half(x);
            let z = hull.middle(x) - height + web + 0.5 * floor;
            vec![rectangle([0.0, z], [width - longeron, 0.5 * floor])]
        });
        parts.push(self.part("body floor".to_owned(), "floor", floor_density, solid));
        Ok(parts)
    }

    /// Longerons at the corners, bent where the nose and the cone start. Posts at the end of
    /// every bay, and a diagonal in every bay, on all four sides.
    pub(super) fn truss(&self, longeron: f64, web: f64) -> Result<Vec<Part>, PartsError> {
        let hull = &self.hull;
        let density = self
            .construction
            .body
            .truss
            .expect("a box body has a truss")
            .density;
        let places = hull.cuts(0.0, hull.length());
        for &x in &places {
            if hull.half(x).iter().any(|&half| half <= longeron) {
                return Err(misfit("body", "longeron", x));
            }
        }
        let mut parts = Vec::new();
        for (height, up) in [("upper", 1.0), ("lower", -1.0)] {
            for (hand, left) in [("right", -1.0), ("left", 1.0)] {
                let half = 0.5 * longeron;
                let solid = along_x(&places, |x| {
                    let [width, tall] = hull.half(x);
                    let at = [left * (width - half), hull.middle(x) + up * (tall - half)];
                    vec![rectangle(at, [half; 2])]
                });
                let name = format!("body {hand} {height} longeron");
                parts.push(self.part(name, "longerons", density, solid));
            }
        }
        let stations = self.stations(web)?;
        let line = "posts and diagonals";
        // The free length of the bay runs from the farthest point that a station has reached.
        let mut reached: f64 = 0.0;
        for (index, station) in stations.iter().enumerate() {
            let bay = [reached, station.from];
            for side in SIDES {
                // Places along the body and across the side.
                let across = |x: f64| self.between_longerons(side, x, longeron);
                if bay[1] - bay[0] > web {
                    let [[low, high], [far_low, far_high]] = bay.map(across);
                    let space = [
                        [bay[0], low],
                        [bay[1], far_low],
                        [bay[1], far_high],
                        [bay[0], high],
                    ];
                    if let Some(corners) = diagonal(space, web) {
                        let solid = self.on_side(side, &corners, web);
                        let name = format!("body {} diagonal {index}", side.name);
                        parts.push(self.part(name, line, density, solid));
                    }
                }
                if station.posts {
                    let [[low, high], [far_low, far_high]] = [station.from, station.to].map(across);
                    if high <= low || far_high <= far_low {
                        return Err(misfit("body", "post", station.from));
                    }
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
            }
            reached = reached.max(station.to);
        }
        Ok(parts)
    }

    /// The ends of the bays from front to rear. Each of the nose, the straight part, and the
    /// cone has a whole number of bays. A plate takes the place of the posts that it meets.
    fn stations(&self, web: f64) -> Result<Vec<Station>, PartsError> {
        let truss = self
            .construction
            .body
            .truss
            .expect("a box body has a truss");
        let length = self.hull.length();
        let [thickness, _] = self.plate("firewall and bulkhead", "plywood.density")?;
        let plates = self.rears().map(|rear| Station {
            from: rear - thickness,
            to: rear,
            posts: false,
        });
        let mut ends = vec![0.0];
        for segment in self.hull.stations.windows(2) {
            let span = segment[1] - segment[0];
            let bays = (span / truss.bay - 1e-9).ceil().max(1.0);
            ends.extend((1..=bays as usize).map(|i| segment[0] + span * i as f64 / bays));
        }
        let [_, nose, cone, _] = self.hull.stations;
        let posts = ends.iter().map(|&x| {
            // A post at a bend lies beside it, on the straight part.
            let shift = if (x - nose).abs() < 1e-9 {
                0.0
            } else if (x - cone).abs() < 1e-9 {
                web
            } else {
                0.5 * web
            };
            let from = (x - shift).clamp(0.0, length - web);
            Station {
                from,
                to: from + web,
                posts: true,
            }
        });
        let mut stations: Vec<_> = posts
            .filter(|post| {
                let meets = |plate: &Station| post.from < plate.to && plate.from < post.to;
                !plates.iter().any(meets)
            })
            .collect();
        stations.extend(plates);
        // No diagonal crosses a bend.
        stations.extend(self.hull.stations.map(|x| Station {
            from: x,
            to: x,
            posts: false,
        }));
        stations.sort_by(|a, b| a.from.total_cmp(&b.from));
        Ok(stations)
    }

    /// The free space across a side at `x`, from the longeron to the longeron.
    fn between_longerons(&self, side: Side, x: f64, longeron: f64) -> Point {
        let ([width, height], middle) = (self.hull.half(x), self.hull.middle(x));
        let (centre, half) = if side.upright {
            (middle, height)
        } else {
            (0.0, width)
        };
        [centre - (half - longeron), centre + (half - longeron)]
    }

    /// A flat piece of a side, flush with the outside.
    fn on_side(&self, side: Side, corners: &[Point], thickness: f64) -> (Loft, Frame) {
        let place = |&[x, v]: &Point| {
            let ([width, height], middle) = (self.hull.half(x), self.hull.middle(x));
            if side.upright {
                [x, side.out * width, v]
            } else {
                [x, v, middle + side.out * height]
            }
        };
        let corners: Vec<_> = corners.iter().map(place).collect();
        let inwards = -side.out * thickness;
        let depth = if side.upright {
            [0.0, inwards, 0.0]
        } else {
            [0.0, 0.0, inwards]
        };
        slab(&corners, depth)
    }
}

/// A strip of `width` from one corner of a four-sided space to the far corner, whose flat ends
/// stay inside the space. `None` where the strip would be shorter than it is wide. The corners
/// turn from the x axis towards the other.
fn diagonal(space: [Point; 4], width: f64) -> Option<[Point; 4]> {
    let minus = |a: Point, b: Point| [a[0] - b[0], a[1] - b[1]];
    let dot = |a: Point, b: Point| a[0] * b[0] + a[1] * b[1];
    let start = space[0];
    let line = minus(space[2], start);
    let length = dot(line, line).sqrt();
    let along = line.map(|value| value / length);
    let aside = [-0.5 * width * along[1], 0.5 * width * along[0]];
    let (mut from, mut to) = (0.0_f64, length);
    for i in 0..4 {
        let edge = minus(space[(i + 1) % 4], space[i]);
        let inwards = [-edge[1], edge[0]];
        let rate = dot(inwards, along);
        for side in [-1.0, 1.0] {
            let corner = [start[0] + side * aside[0], start[1] + side * aside[1]];
            let inside = dot(inwards, minus(corner, space[i]));
            // Where the long side of the strip crosses this edge of the space.
            if rate > 1e-12 {
                from = from.max(-inside / rate);
            } else if rate < -1e-12 {
                to = to.min(-inside / rate);
            }
        }
    }
    let at =
        |distance: f64, side: f64| [0, 1].map(|k| start[k] + distance * along[k] + side * aside[k]);
    (to - from > width).then(|| [at(from, -1.0), at(to, -1.0), at(to, 1.0), at(from, 1.0)])
}
