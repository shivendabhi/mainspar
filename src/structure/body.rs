//! Mass of the body and of a separate tail boom.

use std::f64::consts::{PI, SQRT_2};

use crate::Scalar;
use crate::design::{Body, Boom};
use crate::mass::{Basis, MassItem};
use crate::material::{Layup, Solid};
use crate::structure::surface::{Gauge, Pitch};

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
    pub(crate) fn around(self, width: f64, height: f64) -> [f64; 2] {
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
    /// Average perimeter divided by the largest perimeter.
    pub fullness: f64,
    pub truss: Option<Truss>,
    pub formers: Option<Formers>,
    pub plates: Vec<Plate>,
}

/// Four longerons, with a post and a diagonal on each side of every bay.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Truss {
    pub density: f64,
    pub longeron_area: f64,
    /// Section area of one post or diagonal.
    pub web_area: f64,
    pub bay: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Formers {
    pub pitch: Pitch,
    pub layup: Layup,
    /// Share of the section that is not cut away.
    pub solid_fraction: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plate {
    pub name: &'static str,
    pub layup: Layup,
    pub size: PlateSize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlateSize {
    /// This many plates that fill the largest section, such as a firewall.
    Section(f64),
    /// As wide as the body, over this share of its length.
    Floor(f64),
    /// This many plates, each as long as the body is wide.
    Square(f64),
}

#[derive(Debug, Clone, PartialEq)]
pub struct BoomConstruction {
    pub laminate: Solid,
    /// Laminate thickness, without any core.
    pub wall: Gauge,
    pub core: Layup,
}

pub(super) fn body_items<T: Scalar>(
    body: &Body<T>,
    construction: &BodyConstruction,
) -> Vec<MassItem<T>> {
    let position = [body.length * 0.5, T::from(0.0), T::from(0.0)];
    let item = |name: &'static str, mass: T| MassItem {
        name: name.into(),
        mass,
        position,
        basis: Basis::Calculated,
    };
    let section = construction.cross_section;
    let perimeter = section.perimeter(body.width, body.height) * construction.fullness;
    let shell = perimeter * body.length * construction.shell.areal_mass;
    let mut items = vec![item("body shell", shell)];
    if construction.shell_joints > 0.0 {
        items.push(item("body shell joints", shell * construction.shell_joints));
    }
    if let Some(truss) = &construction.truss {
        let longerons = body.length * 4.0 * truss.longeron_area;
        let bays = body.length / truss.bay;
        let side = perimeter * 0.25;
        let diagonal = (side * side + truss.bay * truss.bay).sqrt();
        let webs = ((bays + 1.0) * side + bays * diagonal) * 4.0 * truss.web_area;
        items.push(item("body longerons", longerons * truss.density));
        items.push(item("body posts and diagonals", webs * truss.density));
    }
    if let Some(formers) = &construction.formers {
        let area = section.area(body.width, body.height) * construction.fullness.powi(2);
        let count = formers.pitch.count(body.length);
        let mass = area * count * formers.layup.areal_mass * formers.solid_fraction;
        items.push(item("body formers", mass));
    }
    for plate in &construction.plates {
        let area = match plate.size {
            PlateSize::Section(count) => section.area(body.width, body.height) * count,
            PlateSize::Floor(share) => body.length * body.width * share,
            PlateSize::Square(count) => body.width * body.width * count,
        };
        items.push(item(plate.name, area * plate.layup.areal_mass));
    }
    items
}

/// Wall at the front of each boom, for `tip_load`, the ultimate load on their rear end.
fn boom_wall<T: Scalar>(boom: &Boom<T>, construction: &BoomConstruction, tip_load: T) -> T {
    let moment = tip_load * boom.length / f64::from(boom.count);
    let front_area = boom.front_diameter.powi(2) * PI * 0.25;
    construction
        .wall
        .thickness(moment / (front_area * construction.laminate.strength))
}

/// Angle in radians that the rear end of the booms turns through under `limit_load`.
pub(super) fn boom_slope<T: Scalar>(
    boom: &Boom<T>,
    construction: &BoomConstruction,
    limit_load: T,
    safety_factor: f64,
) -> T {
    let wall = boom_wall(boom, construction, limit_load * safety_factor);
    let mean_radius = (boom.front_diameter + boom.rear_diameter) * 0.25;
    let inertia = mean_radius.powi(3) * wall * PI;
    let load = limit_load / f64::from(boom.count);
    load * boom.length.powi(2) / (inertia * (2.0 * construction.laminate.modulus))
}

/// Booms in bending from `tip_load`, the ultimate load on their rear end.
pub(super) fn boom_item<T: Scalar>(
    boom: &Boom<T>,
    construction: &BoomConstruction,
    tip_load: T,
    front: T,
) -> MassItem<T> {
    let count = f64::from(boom.count);
    let wall = boom_wall(boom, construction, tip_load);
    let mean_perimeter = (boom.front_diameter + boom.rear_diameter) * 0.5 * PI;
    let areal_mass = wall * construction.laminate.density + construction.core.areal_mass;
    MassItem {
        name: "boom".into(),
        mass: mean_perimeter * boom.length * areal_mass * count,
        position: [front + boom.length * 0.5, T::from(0.0), T::from(0.0)],
        basis: Basis::Calculated,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_body_shell_matches_hand_calculation() {
        let body = Body {
            length: 1.0_f64,
            width: 0.1,
            height: 0.1,
            boom: None,
        };
        let construction = BodyConstruction {
            cross_section: CrossSection::Oval,
            shell: Layup { areal_mass: 0.5 },
            shell_joints: 0.1,
            fullness: 1.0,
            truss: None,
            formers: None,
            plates: vec![],
        };
        // pi * 0.1 m * 1 m * 0.5 kg/m2
        let items = body_items(&body, &construction);
        assert!((items[0].mass - 0.15708).abs() < 1e-5);
        assert!((items[1].mass - 0.015708).abs() < 1e-6);
    }

    #[test]
    fn framed_body_matches_hand_calculation() {
        let body = Body {
            length: 1.0_f64,
            width: 0.2,
            height: 0.1,
            boom: None,
        };
        let plate = |name, size| Plate {
            name,
            layup: Layup { areal_mass: 2.0 },
            size,
        };
        let construction = BodyConstruction {
            cross_section: CrossSection::Box,
            shell: Layup { areal_mass: 0.5 },
            shell_joints: 0.0,
            fullness: 0.8,
            truss: Some(Truss {
                density: 200.0,
                longeron_area: 4e-5,
                web_area: 1e-5,
                bay: 0.16,
            }),
            formers: Some(Formers {
                pitch: Pitch::Count(5.0),
                layup: Layup { areal_mass: 1.0 },
                solid_fraction: 0.5,
            }),
            plates: vec![
                plate("firewall", PlateSize::Section(3.0)),
                plate("floor", PlateSize::Floor(0.5)),
                plate("mounts", PlateSize::Square(2.0)),
            ],
        };
        let expected = [
            0.6 * 0.8 * 0.5,
            4.0 * 4e-5 * 200.0,
            // Sides are 0.12 m, so diagonals are 0.2 m, over 6.25 bays.
            4.0 * (7.25 * 0.12 + 6.25 * 0.2) * 1e-5 * 200.0,
            0.02 * 0.64 * 5.0 * 0.5,
            0.02 * 3.0 * 2.0,
            0.1 * 2.0,
            0.08 * 2.0,
        ];
        let items = body_items(&body, &construction);
        assert_eq!(items.len(), expected.len());
        for (item, want) in items.iter().zip(expected) {
            assert!(
                (item.mass - want).abs() < 1e-12_f64,
                "{item:?} is not {want}"
            );
        }
    }

    #[test]
    fn boom_wall_carries_the_tail_load() {
        let boom = Boom {
            count: 1,
            length: 1.0_f64,
            front_diameter: 0.04,
            rear_diameter: 0.02,
        };
        let construction = BoomConstruction {
            laminate: Solid {
                density: 1600.0,
                modulus: 50e9,
                strength: 100e6,
            },
            wall: Gauge::Sized { minimum: 0.0 },
            core: Layup::default(),
        };
        // t = 100 N m / (pi * 0.02^2 * 100e6) = 0.796 mm.
        // Mass = pi * 0.03 * 1 * 0.796e-3 * 1600 = 120 g.
        let item = boom_item(&boom, &construction, 100.0, 0.5);
        assert!((item.mass - 0.120).abs() < 1e-4, "{}", item.mass);
        // Two booms each need half the wall, so the mass stays the same.
        let pair = Boom { count: 2, ..boom };
        let item = boom_item(&pair, &construction, 100.0, 0.5);
        assert!((item.mass - 0.120).abs() < 1e-4, "{}", item.mass);
        // The mean radius is 15 mm, so I = pi * 0.015^3 * 0.796e-3 = 8.44e-9 m4, and the
        // slope is (100 N / 1.5) * 1^2 / (2 * 50e9 * 8.44e-9).
        let slope = boom_slope(&boom, &construction, 100.0 / 1.5, 1.5);
        assert!((slope - 0.0790).abs() < 1e-4, "{slope}");
        // At a fixed 1 mm each boom weighs pi * 0.03 * 0.001 * 1600 = 150.8 g.
        let fixed = BoomConstruction {
            wall: Gauge::Fixed(0.001),
            ..construction
        };
        let item = boom_item(&pair, &fixed, 100.0, 0.5);
        assert!((item.mass - 0.3016).abs() < 1e-4, "{}", item.mass);
    }
}
