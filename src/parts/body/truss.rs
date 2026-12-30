//! A box of four longerons with posts and diagonals, and its plates.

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
        [self.hull.stations[1], self.boom_start()]
    }

    /// The front and rear end of the wing mount.
    fn wing_mount(&self) -> [f64; 2] {
        let design = &self.aircraft.design;
        [-0.5, 0.5].map(|side| design.wing.x + side * design.body.width)
    }

    /// Height of the top of the floor under the straight part of a wood body.
    pub(super) fn floor_top(&self, level: f64) -> f64 {
        let [floor, _] = self.plate("floor");
        floor + level - self.aircraft.design.body.height
    }

    /// The firewall, the bulkhead, the mounts of the wing and of the gear, and the floor.
    pub(super) fn plates(
        &self,
        longeron: f64,
        upright: f64,
        level: f64,
    ) -> Result<Vec<Part>, PartsError> {
        let (hull, design) = (&self.hull, &self.aircraft.design);
        let mut parts = Vec::new();
        let [thickness, density] = self.plate("firewall and bulkhead");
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

        // From either side to the longerons, or to the posts where those are wider.
        let beside = longeron.max(upright);
        // Flush in the top wall between the upper longerons, and outside under the body.
        let line = "wing and gear mounts";
        let [_, mount_density] = self.plate(line);
        let [wing, gear] = self.sizes.mounts;
        let [front, rear] = self.wing_mount();
        if front < 0.0 || rear > hull.length() {
            return Err(misfit("body", "mount", design.wing.x));
        }
        let places = hull.cuts(front, rear);
        if places.iter().any(|&x| hull.half(x)[0] <= beside) {
            return Err(misfit("body", "mount", design.wing.x));
        }
        let above = along_x(&places, |x| {
            let [width, height] = hull.half(x);
            let z = hull.middle(x) + height - 0.5 * wing;
            vec![rectangle([0.0, z], [width - beside, 0.5 * wing])]
        });
        parts.push(self.part("body wing mount".to_owned(), line, mount_density, above));
        let bottom = places.iter().map(|&x| hull.middle(x) - hull.half(x)[1]);
        let z = bottom.fold(f64::MAX, f64::min) - 0.5 * gear;
        let below = along_x(&[front, rear], |_| {
            vec![rectangle([0.0, z], [0.5 * design.body.width, 0.5 * gear])]
        });
        parts.push(self.part("body gear mount".to_owned(), line, mount_density, below));

        // On the bottom posts, between the bottom longerons.
        let [floor, floor_density] = self.plate("floor");
        let plates = &self.construction.body.plates;
        let share = plates.iter().find_map(|plate| match plate.size {
            PlateSize::Floor(share) => Some(share),
            _ => None,
        });
        let nose = hull.stations[1];
        let end = nose + share.expect("a truss body has a floor") * hull.length();
        // A sheet stays flat, so it ends where the bottom starts to rise.
        let end = end.min(hull.stations[2]).min(rears[1] - thickness);
        let places = hull.cuts(nose, end);
        if end <= nose || places.iter().any(|&x| hull.half(x)[0] <= beside) {
            return Err(misfit("body", "floor", nose));
        }
        let solid = along_x(&places, |x| {
            let [width, height] = hull.half(x);
            let z = hull.middle(x) - height + level + 0.5 * floor;
            vec![rectangle([0.0, z], [width - beside, 0.5 * floor])]
        });
        parts.push(self.part("body floor".to_owned(), "floor", floor_density, solid));
        Ok(parts)
    }

    /// Longerons at the corners, bent where the nose and the cone start. Posts at the end of
    /// every bay, and a diagonal in every bay, on all four sides. `webs` are the sides of the
    /// posts and diagonals in the upright walls and in the level ones.
    pub(super) fn truss(&self, longeron: f64, webs: [f64; 2]) -> Result<Vec<Part>, PartsError> {
        let hull = &self.hull;
        let density = self
            .construction
            .body
            .truss
            .expect("a box body has a truss")
            .density;
        let places = hull.cuts(0.0, hull.length());
        let narrow = |&x: &f64| hull.half(x).iter().any(|&half| half <= longeron);
        // Posts that are all wider than a longeron would meet where two walls do.
        if places.iter().any(narrow) || webs.iter().all(|&web| web > longeron) {
            return Err(misfit("body", "longeron", 0.0));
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
        let line = "posts and diagonals";
        for side in SIDES {
            let web = if side.upright { webs[0] } else { webs[1] };
            // Places along the body and across the side.
            let across = |x: f64| self.between_longerons(side, x, longeron);
            // The free length of a bay runs from the farthest point that a station has reached.
            let mut reached: f64 = 0.0;
            for (index, station) in self.stations(side, web).iter().enumerate() {
                let bay = [reached, station.from];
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
                reached = reached.max(station.to);
            }
        }
        Ok(parts)
    }

    /// The ends of the bays from front to rear. Each of the nose, the straight part, and the
    /// cone has a whole number of bays. A plate takes the place of the posts that it meets.
    fn stations(&self, side: Side, web: f64) -> Vec<Station> {
        let truss = self
            .construction
            .body
            .truss
            .expect("a box body has a truss");
        let length = self.hull.length();
        let [thickness, _] = self.plate("firewall and bulkhead");
        let across = self.rears().map(|rear| [rear - thickness, rear]);
        // The wing mount is part of the upper wall.
        let upper = !side.upright && side.out > 0.0;
        let mount = upper.then(|| self.wing_mount());
        let plates = across.into_iter().chain(mount).map(|[from, to]| Station {
            from,
            to,
            posts: false,
        });
        let plates: Vec<_> = plates.collect();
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
        stations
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
    fn on_side(&self, side: Side, corners: &[Point], thickness: f64) -> Shape {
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
