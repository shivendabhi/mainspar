//! Mass of the body. Loads size its longerons and the plates under its mounts.

use std::f64::consts::{PI, SQRT_2};

use crate::Scalar;
use crate::design::Body;
use crate::loads::{larger, smaller};
use crate::mass::MassItem;
use crate::material::{Layup, Solid};
use crate::structure::surface::count_at_spacing;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrossSection {
    Box,
    Oval,
}

impl CrossSection {
    fn perimeter<T: Scalar>(self, width: T, height: T) -> T {
        match self {
            Self::Box => (width + height) * 2.0,
            // Ramanujan's first formula for an ellipse.
            Self::Oval => {
                let (a, b) = (width * 0.5, height * 0.5);
                let root = ((a * 3.0 + b) * (a + b * 3.0)).sqrt();
                ((a + b) * 3.0 - root) * PI
            }
        }
    }

    /// Width and height of the smallest section that a box fits into.
    pub(crate) fn around<T: Scalar>(self, width: T, height: T) -> [T; 2] {
        let growth = match self {
            Self::Box => 1.0,
            Self::Oval => SQRT_2,
        };
        [width * growth, height * growth]
    }

    fn area<T: Scalar>(self, width: T, height: T) -> T {
        match self {
            Self::Box => width * height,
            Self::Oval => width * height * PI * 0.25,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct BodyConstruction {
    pub cross_section: CrossSection,
    pub shell: Layup,
    /// Laps, flanges, and doublers, divided by the shell mass.
    pub shell_joints: f64,
    pub truss: Option<Truss>,
    pub formers: Option<Formers>,
    pub plates: Vec<Plate>,
}

/// Four longerons, with a post and a diagonal on each side of every bay.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Truss {
    /// Average of the woods in it.
    pub density: f64,
    /// The weakest wood of the longerons, which is the one at the rear.
    pub rear_wood: Solid,
    /// Section area of one longeron where the loads need less.
    pub minimum_longeron_area: f64,
    /// Section area of one post or diagonal where the loads need less.
    pub minimum_web_area: f64,
    pub bay: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Formers {
    /// Distance from one former to the next.
    pub spacing: f64,
    pub layup: Layup,
    /// Share of the section that is not cut away.
    pub solid_fraction: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plate {
    /// Without "body", which its line in the mass list starts with.
    pub name: &'static str,
    pub density: f64,
    /// Of a mount, where the loads need less.
    pub thickness: f64,
    pub size: PlateSize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlateSize {
    /// This many plates that fill the largest section, spread evenly from the end of the nose to
    /// the start of the cone.
    Section(f64),
    /// As wide as the body, over this share of its length, from the end of the nose.
    Floor(f64),
    /// One plate under the wing and one over the landing gear, each as long as the body is wide.
    /// `strength` is that of the plate in bending.
    Mounts { strength: f64 },
}

/// Ultimate loads on the body, in newtons.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct BodyLoads<T> {
    /// On the mount of the wing.
    pub wing: T,
    /// On the mount of the landing gear.
    pub gear: T,
    /// Across the body, at the tail.
    pub tail: T,
}

/// Sizes that follow from the loads, or from stock where the loads need less. The mass list and
/// the parts both read them here.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct BodySizes<T> {
    /// `None` for a body without a truss.
    pub truss: Option<TrussSizes<T>>,
    /// Thickness of the plate under the wing, and of the one over the landing gear.
    pub mounts: [T; 2],
}

/// Section areas of one longeron, and of one post or diagonal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TrussSizes<T> {
    pub longeron_area: T,
    /// In the walls at the two sides.
    pub upright_web_area: T,
    /// In the walls at the top and the bottom.
    pub level_web_area: T,
}

pub(super) fn body_sizes<T: Scalar>(
    body: &Body<T>,
    construction: &BodyConstruction,
    loads: &BodyLoads<T>,
    wing_x: T,
    tail_arm: T,
) -> BodySizes<T> {
    let truss = construction.truss.as_ref().map(|truss| {
        let (side, diagonal) = wall(body, construction.cross_section, truss);
        // The upright walls carry the weight, and all four carry the load of the tail or the fin.
        let upright = loads.tail + loads.wing * ON_BOARD;
        TrussSizes {
            longeron_area: longeron_area(body, truss, loads, wing_x, tail_arm),
            upright_web_area: web_area(truss, upright, side, diagonal),
            level_web_area: web_area(truss, loads.tail, side, diagonal),
        }
    });
    let mounts = construction
        .plates
        .iter()
        .find_map(|plate| match plate.size {
            PlateSize::Mounts { strength } => Some(
                [loads.wing, loads.gear]
                    .map(|load| larger(mount_thickness(load, strength), T::from(plate.thickness))),
            ),
            _ => None,
        });
    BodySizes {
        truss,
        mounts: mounts.unwrap_or([T::from(0.0); 2]),
    }
}

/// Mean side of the section, and the length of a diagonal on it.
fn wall<T: Scalar>(body: &Body<T>, section: CrossSection, truss: &Truss) -> (T, T) {
    let side = section.perimeter(body.width, body.height) * body.mean_perimeter() * 0.25;
    (side, (side * side + truss.bay * truss.bay).sqrt())
}

/// The lines of the body, before glue. The mounts sit at the wing, at `wing_x`.
pub(super) fn body_items<T: Scalar>(
    body: &Body<T>,
    construction: &BodyConstruction,
    loads: &BodyLoads<T>,
    wing_x: T,
    tail_arm: T,
) -> Vec<MassItem<T>> {
    let item_at = |part: &str, mass: T, x: T| {
        MassItem::calculated(
            format!("body {part}"),
            mass,
            [x, T::from(0.0), T::from(0.0)],
        )
    };
    let item = |part: &str, mass: T| item_at(part, mass, body.surface_centre());
    let section = construction.cross_section;
    let perimeter = section.perimeter(body.width, body.height) * body.mean_perimeter();
    let shell = perimeter * body.length * construction.shell.areal_mass;
    let mut items = vec![item("shell", shell)];
    if construction.shell_joints > 0.0 {
        items.push(item("joints", shell * construction.shell_joints));
    }
    let sizes = body_sizes(body, construction, loads, wing_x, tail_arm);
    if let (Some(truss), Some(sizes)) = (&construction.truss, sizes.truss) {
        let longerons = body.length * 4.0 * sizes.longeron_area;
        let bays = body.length / truss.bay;
        let (side, diagonal) = wall(body, section, truss);
        let areas = sizes.upright_web_area + sizes.level_web_area;
        let webs = ((bays + 1.0) * side + bays * diagonal) * 2.0 * areas;
        items.push(item_at(
            "longerons",
            longerons * truss.density,
            body.length * 0.5,
        ));
        items.push(item("posts and diagonals", webs * truss.density));
    }
    if let Some(formers) = &construction.formers {
        let area = section.area(body.width, body.height) * body.mean_section();
        let count: T = count_at_spacing(body.length, formers.spacing);
        let mass = area * count * formers.layup.areal_mass * formers.solid_fraction;
        items.push(item("formers", mass));
    }
    for plate in &construction.plates {
        let (volume, x) = match plate.size {
            PlateSize::Section(count) => (
                section.area(body.width, body.height) * count * plate.thickness,
                (body.nose.length + body.length - body.cone.length) * 0.5,
            ),
            PlateSize::Floor(share) => (
                body.length * body.width * share * plate.thickness,
                body.nose.length + body.length * share * 0.5,
            ),
            PlateSize::Mounts { .. } => {
                let [wing, gear] = sizes.mounts;
                (body.width * body.width * (wing + gear), wing_x)
            }
        };
        items.push(item_at(plate.name, volume * plate.density, x));
    }
    items
}

/// Share of the lift that the body passes from what lies on one side of the wing.
const ON_BOARD: f64 = 0.5;

/// Section area of one longeron. The loads bend the body most at the wing, and in the thinner
/// cone where the boom starts. Two longerons are pushed and two are pulled. The posts hold them
/// straight, and each bay buckles as a strut with hinged ends.
fn longeron_area<T: Scalar>(
    body: &Body<T>,
    truss: &Truss,
    loads: &BodyLoads<T>,
    wing_x: T,
    tail_arm: T,
) -> T {
    let wood = truss.rear_wood;
    let depth = smaller(body.width, body.height);
    let push = |moment: T, x: T| {
        let between = depth * body.size_at(x) - truss.minimum_longeron_area.sqrt();
        moment / (between * 2.0)
    };
    // As if this share of everything on board lay evenly between the wing and the cone.
    let reach = larger(body.length - body.cone.length - wing_x, T::from(0.0));
    let on_board = loads.wing * ON_BOARD * reach * 0.5;
    let mut force = push(loads.tail * tail_arm + on_board, wing_x);
    if let Some(boom) = &body.boom {
        let front = wing_x + tail_arm - boom.length;
        force = larger(force, push(loads.tail * boom.length, front));
    }
    let needed = strut_area(&wood, force, T::from(truss.bay));
    larger(needed, T::from(truss.minimum_longeron_area))
}

/// Section area of the posts and diagonals of two opposite walls that carry `shear` together.
/// The posts are pushed and the diagonals are pulled. Balsa is at least as strong pulled as
/// pushed.
fn web_area<T: Scalar>(truss: &Truss, shear: T, side: T, diagonal: T) -> T {
    let push = shear * 0.5;
    let pulled = push * diagonal / (side * truss.rear_wood.strength);
    let needed = larger(pulled, strut_area(&truss.rear_wood, push, side));
    larger(needed, T::from(truss.minimum_web_area))
}

/// Section area of a square strut with hinged ends that `push` neither crushes nor buckles.
fn strut_area<T: Scalar>(wood: &Solid, push: T, length: T) -> T {
    let crushed = push / wood.strength;
    // Euler's formula, with area^2 / 12 as the second moment of a square.
    let buckled = (push * 12.0 / wood.modulus).sqrt() * length / PI;
    larger(crushed, buckled)
}

/// Thickness of a square plate that rests on both sides of the body and takes `load` along its
/// centre line, from `stress = 6 (load width / 4) / (width thickness^2)`.
fn mount_thickness<T: Scalar>(load: T, strength: f64) -> T {
    (load * 1.5 / strength).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{Boom, Taper};

    const NO_LOADS: BodyLoads<f64> = BodyLoads {
        wing: 0.0,
        gear: 0.0,
        tail: 0.0,
    };
    const WOOD: Solid = Solid {
        density: 140.0,
        modulus: 3e9,
        strength: 10e6,
    };

    /// Loses a fifth of its perimeter in its nose and cone.
    fn body(width: f64, height: f64) -> Body<f64> {
        Body {
            length: 1.0,
            width,
            height,
            nose: Taper {
                length: 0.2,
                end: 0.5,
            },
            cone: Taper {
                length: 0.6,
                end: 0.5,
            },
            boom: None,
        }
    }

    #[test]
    fn round_body_shell_matches_hand_calculation() {
        let body = body(0.1, 0.1);
        let construction = BodyConstruction {
            cross_section: CrossSection::Oval,
            shell: Layup { areal_mass: 0.5 },
            shell_joints: 0.1,
            truss: None,
            formers: None,
            plates: vec![],
        };
        // pi * 0.1 m, at 0.8 of the largest perimeter, * 1 m * 0.5 kg/m2
        let items = body_items(&body, &construction, &NO_LOADS, 0.45, 1.0);
        assert!((items[0].mass - 0.125664).abs() < 1e-5);
        assert!((items[1].mass - 0.0125664).abs() < 1e-6);
        // Trapezoids of 0.15, 0.2, and 0.45 m, around 0.1111, 0.3, and 0.6667 m.
        assert!((items[0].position[0] - 0.470833).abs() < 1e-6);
    }

    #[test]
    fn framed_body_matches_hand_calculation() {
        let body = body(0.2, 0.1);
        let plate = |name, size| Plate {
            name,
            density: 500.0,
            thickness: 0.004,
            size,
        };
        let construction = BodyConstruction {
            cross_section: CrossSection::Box,
            shell: Layup { areal_mass: 0.5 },
            shell_joints: 0.0,
            truss: Some(Truss {
                density: 200.0,
                rear_wood: WOOD,
                minimum_longeron_area: 4e-5,
                minimum_web_area: 1e-5,
                bay: 0.16,
            }),
            formers: Some(Formers {
                spacing: 0.25,
                layup: Layup { areal_mass: 1.0 },
                solid_fraction: 0.5,
            }),
            plates: vec![
                plate("firewall", PlateSize::Section(3.0)),
                plate("floor", PlateSize::Floor(0.5)),
                plate("mounts", PlateSize::Mounts { strength: 50e6 }),
            ],
        };
        let expected = [
            0.6 * 0.8 * 0.5,
            4.0 * 4e-5 * 200.0,
            // Sides are 0.12 m, so diagonals are 0.2 m, over 6.25 bays.
            4.0 * (7.25 * 0.12 + 6.25 * 0.2) * 1e-5 * 200.0,
            0.02 * 2.0 / 3.0 * 5.0 * 0.5,
            0.02 * 3.0 * 2.0,
            0.1 * 2.0,
            0.08 * 2.0,
        ];
        let items = body_items(&body, &construction, &NO_LOADS, 0.45, 1.0);
        assert_eq!(items.len(), expected.len());
        for (item, want) in items.iter().zip(expected) {
            assert!(
                (item.mass - want).abs() < 1e-12_f64,
                "{item:?} is not {want}"
            );
        }
        // Between 0.2 and 0.4 m, from 0.2 m to 0.7 m, and at the wing.
        let places = items[4..].iter().map(|item| item.position[0]);
        for (x, want) in places.zip([0.3, 0.45, 0.45]) {
            assert!((x - want).abs() < 1e-12_f64, "{x} is not {want}");
        }

        let loads = BodyLoads {
            wing: 1200.0,
            gear: 300.0,
            tail: 100.0,
        };
        let items = body_items(&body, &construction, &loads, 0.45, 1.0);
        // sqrt(1.5 * 1200 / 50e6) = 6 mm under the wing. The gear needs 3 mm and gets 4 mm.
        assert!((items[6].mass - 0.04 * 0.010 * 500.0).abs() < 1e-12_f64);
        // The cone has 23 / 24 of the full height at the wing. 100 N m over
        // 2 * (0.0958333 - 0.0063246) m push with 558.6 N, which need 55.9 mm2 at 10 MPa.
        // Buckling needs 0.16 / pi * sqrt(12 * 558.6 / 3e9) = 76.1 mm2.
        let area = items[1].mass / (4.0 * 200.0);
        assert!((area - 76.1e-6).abs() < 0.1e-6_f64, "{area}");
    }

    #[test]
    fn longerons_carry_the_payload_and_the_boom() {
        let mut body = body(0.2, 0.1);
        body.boom = Some(Boom {
            count: 1,
            length: 0.9,
            front_diameter: 0.03,
            rear_diameter: 0.02,
        });
        let truss = Truss {
            density: 200.0,
            rear_wood: WOOD,
            minimum_longeron_area: 4e-5,
            minimum_web_area: 1e-5,
            bay: 0.01,
        };
        let loads = |wing, tail| BodyLoads {
            wing,
            tail,
            ..NO_LOADS
        };
        // 1000 N lie 0.1 m behind the wing on average, as the cone starts at 0.4 m. 100 N m over
        // 2 * (0.1 - 0.0063246) m push with 533.8 N, on 10 MPa.
        let area = longeron_area(&body, &truss, &loads(2000.0, 0.0), 0.2, 1.7);
        assert!((area - 53.38e-6).abs() < 0.01e-6_f64, "{area}");
        // The boom starts 0.1 m from the end, where the body has 7 / 12 of its height. 90 N m
        // over 2 * (0.0583333 - 0.0063246) m push with 865.2 N.
        let area = longeron_area(&body, &truss, &loads(0.0, 100.0), 0.8, 1.0);
        assert!((area - 86.52e-6).abs() < 0.01e-6_f64, "{area}");
    }

    #[test]
    fn posts_and_diagonals_carry_the_shear() {
        let truss = Truss {
            density: 200.0,
            rear_wood: WOOD,
            minimum_longeron_area: 4e-5,
            minimum_web_area: 1e-5,
            bay: 0.16,
        };
        let area = |shear: f64| web_area(&truss, shear, 0.12, 0.2);
        // Each diagonal pulls with 600 N * 0.2 / 0.12, on 10 MPa.
        assert!((area(1200.0) - 100e-6).abs() < 1e-12_f64);
        // Posts that carry 100 N buckle below 0.12 / pi * sqrt(12 * 100 / 3e9).
        assert!((area(200.0) - 24.16e-6).abs() < 0.01e-6_f64);
        assert_eq!(area(0.0), 1e-5);
    }
}
