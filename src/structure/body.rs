//! Mass of the body.

use std::f64::consts::{PI, SQRT_2};

use crate::Scalar;
use crate::design::Body;
use crate::mass::MassItem;
use crate::material::Layup;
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
    pub layup: Layup,
    pub size: PlateSize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlateSize {
    /// This many plates that fill the largest section, spread evenly from the end of the nose to
    /// the start of the cone.
    Section(f64),
    /// As wide as the body, over this share of its length, from the end of the nose.
    Floor(f64),
    /// This many plates, each as long as the body is wide.
    Square(f64),
}

/// The lines of the body, before glue. The mounts sit at the wing, at `wing_x`.
pub(super) fn body_items<T: Scalar>(
    body: &Body<T>,
    construction: &BodyConstruction,
    wing_x: T,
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
    if let Some(truss) = &construction.truss {
        let longerons = body.length * 4.0 * truss.longeron_area;
        let bays = body.length / truss.bay;
        let side = perimeter * 0.25;
        let diagonal = (side * side + truss.bay * truss.bay).sqrt();
        let webs = ((bays + 1.0) * side + bays * diagonal) * 4.0 * truss.web_area;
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
        let (area, x) = match plate.size {
            PlateSize::Section(count) => (
                section.area(body.width, body.height) * count,
                (body.nose.length + body.length - body.cone.length) * 0.5,
            ),
            PlateSize::Floor(share) => (
                body.length * body.width * share,
                body.nose.length + body.length * share * 0.5,
            ),
            PlateSize::Square(count) => (body.width * body.width * count, wing_x),
        };
        items.push(item_at(plate.name, area * plate.layup.areal_mass, x));
    }
    items
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::Taper;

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
        let items = body_items(&body, &construction, 0.45);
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
            layup: Layup { areal_mass: 2.0 },
            size,
        };
        let construction = BodyConstruction {
            cross_section: CrossSection::Box,
            shell: Layup { areal_mass: 0.5 },
            shell_joints: 0.0,
            truss: Some(Truss {
                density: 200.0,
                longeron_area: 4e-5,
                web_area: 1e-5,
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
                plate("mounts", PlateSize::Square(2.0)),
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
        let items = body_items(&body, &construction, 0.45);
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
    }
}
