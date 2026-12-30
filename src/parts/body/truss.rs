//! A box of four longerons with posts and diagonals, and its plates.

use super::hull::Sticks;
use super::{Fuselage, Part, PartsError, Shape, along_x, misfit};
use crate::parts::loft::{Point, polygon, rectangle, slab};
use crate::structure::{Plate, PlateSize};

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
        self.plate("floor").thickness + level + self.hull.bottom()
    }

    /// The firewall, the bulkhead, the mounts of the wing and of the gear, and the floor.
    pub(super) fn plates(&self, sticks: Sticks) -> Result<Vec<Part>, PartsError> {
        let (hull, design) = (&self.hull, &self.aircraft.design);
        let mut parts = Vec::new();
        let &Plate {
            thickness, density, ..
        } = self.plate("firewall and bulkhead");
        let step = sticks.longeron;
        let rears = self.rears();
        for (name, rear) in ["firewall", "bulkhead"].into_iter().zip(rears) {
            let places = hull.cuts(rear - thickness, rear);
            // The whole outline, less the corners where the longerons pass.
            let solid = along_x(&places, |x| {
                let ([width, height], at) = (hull.half(x), hull.middle(x));
                let (inner, low, high) = (width - step, at - height, at + height);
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

        let beside = sticks.beside();
        // Flush in the top wall between the upper longerons, and outside under the body.
        let line = "wing and gear mounts";
        let mount_density = self.plate(line).density;
        let [wing, gear] = self.sizes.mounts;
        let [front, rear] = self.wing_mount();
        if front < 0.0 || rear > hull.length() {
            return Err(misfit("body", "mount", design.wing.x));
        }
        let places = hull.cuts(front, rear);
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
        let plate = self.plate("floor");
        let PlateSize::Floor(share) = plate.size else {
            unreachable!("the floor has the size of a floor");
        };
        let floor = plate.thickness;
        let nose = hull.stations[1];
        let end = nose + share * hull.length();
        // A sheet stays flat, so it ends where the bottom starts to rise.
        let end = end.min(hull.stations[2]).min(rears[1] - thickness);
        if end <= nose {
            return Err(misfit("body", "floor", nose));
        }
        let places = hull.cuts(nose, end);
        let solid = along_x(&places, |x| {
            let [width, height] = hull.half(x);
            let z = hull.middle(x) - height + sticks.level + 0.5 * floor;
            vec![rectangle([0.0, z], [width - beside, 0.5 * floor])]
        });
        parts.push(self.part("body floor".to_owned(), "floor", plate.density, solid));
        Ok(parts)
    }

    /// Longerons at the corners, bent where the nose and the cone start. Posts at the end of
    /// every bay, and a diagonal in every bay, on all four sides.
    pub(super) fn truss(&self, sticks: Sticks) -> Vec<Part> {
        let hull = &self.hull;
        let Sticks {
            longeron, density, ..
        } = sticks;
        let places = hull.cuts(0.0, hull.length());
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
            let web = if side.upright {
                sticks.upright
            } else {
                sticks.level
            };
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
        let upper = !side.upright && side.out > 0.0;
        let mount = upper.then(|| self.wing_mount());
        let plates = across.into_iter().chain(mount).map(|[from, to]| Station {
            from,
            to,
            posts: false,
        });
        let plates: Vec<_> = plates.collect();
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
                let meets = |plate: &Station| post.from < plate.to && plate.from < post.to;
                !plates.iter().any(meets)
            })
            .collect();
        stations.extend(plates);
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
