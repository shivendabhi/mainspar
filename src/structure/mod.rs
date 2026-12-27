//! Turns outer dimensions, construction, and loads into a mass list.

mod beam;
mod body;
mod range;
mod section;
mod style;
mod surface;

use thiserror::Error;

pub use beam::{HalfSpan, Station};
pub use body::{
    BodyConstruction, BoomConstruction, CrossSection, Formers, Plate, PlateSize, Truss,
};
pub(crate) use range::Spread;
pub use range::mass_range;
pub use section::{Tube, TubeShape};
pub use style::{BodyStyle, Style, TailStyle, WingStyle};
pub use surface::{
    Core, Gauge, Pitch, Ribs, Skin, Spar, Strip, SurfaceConstruction, SurfaceLoads, surface_items,
    wetted_area,
};

use crate::Scalar;
use crate::design::{Design, Surface, Tail};
use crate::loads::{GRAVITY, LoadRequirements, larger};
use crate::mass::{Basis, MassItem, MassList};

#[derive(Debug, Clone, PartialEq, Error)]
pub enum StructureError {
    #[error("the {component} spar cannot carry its load at any wall thickness")]
    SparTooSmall { component: String },
    #[error("the design has a boom, but the construction does not describe it")]
    BoomNotDescribed,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Construction {
    pub wing: SurfaceConstruction,
    pub tail: SurfaceConstruction,
    pub body: BodyConstruction,
    /// Required when the design has a boom.
    pub boom: Option<BoomConstruction>,
    pub allowances: Allowances,
}

/// Masses that are a share of something else.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Allowances {
    /// Glue, divided by the mass of the parts that it joins.
    pub glue: f64,
    /// Landing gear, divided by the takeoff mass.
    pub landing_gear: f64,
    /// Finished mass of the wing, tail, and body, divided by the mass of the parts
    /// and glue that were planned. One builder makes all three.
    pub as_built: f64,
}

/// Every line of the airframe mass, plus the `equipment` that the caller supplies:
/// the power system, electronics, and payload.
///
/// `design.power` is not read, because its masses belong in `equipment`.
/// `takeoff_mass` sets the loads. The caller must make it agree with the list.
pub fn mass_list<T: Scalar>(
    design: &Design<T>,
    construction: &Construction,
    requirements: &LoadRequirements<T>,
    takeoff_mass: T,
    equipment: &[MassItem<T>],
) -> Result<MassList<T>, StructureError> {
    let zero = T::from(0.0);
    let limit = requirements.limit_loads(&design.wing.surface, takeoff_mass);
    let Allowances {
        glue,
        landing_gear,
        as_built,
    } = construction.allowances;
    let mut items = surface_items(
        "wing",
        &design.wing.surface,
        &construction.wing,
        SurfaceLoads {
            limit: limit.wing,
            safety_factor: requirements.safety_factor,
            max_tip_deflection: requirements.max_tip_deflection,
        },
        [design.wing.x, zero, zero],
    )?;
    finish("wing", &mut items, glue, as_built);

    let tail_x = design.wing.x + design.tail.arm;
    let tail_items = |name: &str, surface: &Surface<T>, height: T| {
        let loads = SurfaceLoads {
            limit: limit.tail_pressure * surface.area(),
            safety_factor: requirements.safety_factor,
            max_tip_deflection: None,
        };
        let position = [tail_x, zero, height];
        let mut items = surface_items(name, surface, &construction.tail, loads, position)?;
        finish(name, &mut items, glue, as_built);
        Ok(items)
    };
    let Tail { surface, fin, .. } = &design.tail;
    let name = if fin.is_some() {
        "horizontal tail"
    } else {
        "tail"
    };
    let mut tail = tail_items(name, surface, zero)?;
    let mut tail_area = surface.area();
    if let Some(fin) = fin {
        tail.extend(fin_items(fin, &tail_items)?);
        tail_area = larger(tail_area, fin.area());
    }
    let tail_mass: T = tail.iter().map(|item| item.mass).sum();
    items.extend(tail);

    let mut body = body::body_items(&design.body, &construction.body);
    finish("body", &mut body, glue, as_built);
    items.extend(body);

    if let Some(boom) = &design.body.boom {
        let boom_construction = construction
            .boom
            .as_ref()
            .ok_or(StructureError::BoomNotDescribed)?;
        let flight = limit.tail_pressure * tail_area;
        let landing = tail_mass * requirements.landing_factor * GRAVITY;
        let load = larger(flight, landing) * requirements.safety_factor;
        let front = tail_x - boom.length;
        items.push(body::boom_item(boom, boom_construction, load, front));
    }
    if landing_gear > 0.0 {
        items.push(MassItem {
            name: "landing gear".into(),
            mass: takeoff_mass * landing_gear,
            position: [design.wing.x, zero, zero],
            basis: Basis::Calculated,
        });
    }
    items.extend_from_slice(equipment);
    Ok(MassList { items })
}

/// Angle in radians that a boom bends through at the tail, under the limit load on the
/// tail. It is zero without a boom.
pub fn boom_slope<T: Scalar>(
    design: &Design<T>,
    construction: &Construction,
    requirements: &LoadRequirements<T>,
    takeoff_mass: T,
) -> Result<T, StructureError> {
    let Some(boom) = &design.body.boom else {
        return Ok(T::from(0.0));
    };
    let boom_construction = construction
        .boom
        .as_ref()
        .ok_or(StructureError::BoomNotDescribed)?;
    let limit = requirements.limit_loads(&design.wing.surface, takeoff_mass);
    Ok(body::boom_slope(
        boom,
        boom_construction,
        limit.tail_pressure * design.tail.lifting_area(),
        requirements.safety_factor,
    ))
}

/// Adds the glue of a component, and scales its lines to the finished mass.
fn finish<T: Scalar>(component: &str, items: &mut Vec<MassItem<T>>, glue: f64, as_built: f64) {
    let parts = MassList {
        items: std::mem::take(items),
    };
    let centre = parts.centre_of_gravity();
    let glue_mass = parts.total() * glue;
    items.extend(parts.items);
    if let Some(position) = centre.filter(|_| glue > 0.0) {
        items.push(MassItem {
            name: format!("{component} glue").into(),
            mass: glue_mass,
            position,
            basis: Basis::Calculated,
        });
    }
    for item in items {
        item.mass *= as_built;
    }
}

/// A fin is half of a surface that has twice its span.
fn fin_items<T: Scalar>(
    fin: &Surface<T>,
    tail_items: &impl Fn(&str, &Surface<T>, T) -> Result<Vec<MassItem<T>>, StructureError>,
) -> Result<Vec<MassItem<T>>, StructureError> {
    let mirrored = Surface {
        span: fin.span * 2.0,
        ..*fin
    };
    let mut items = tail_items("vertical tail", &mirrored, fin.span * 0.5)?;
    for item in &mut items {
        item.mass *= 0.5;
    }
    Ok(items)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{Battery, Body, Boom, Motor, Power, Propeller, Wing};
    use crate::material::{Layup, Solid};

    /// Skins of 0.5 kg/m2 on flat surfaces, so that areas are easy to check.
    fn aircraft() -> (Design<f64>, Construction) {
        let surface = |span, chord| Surface {
            span,
            root_chord: chord,
            tip_chord: chord,
            thickness_ratio: 0.0,
        };
        let skinned = SurfaceConstruction {
            spar: None,
            spar_joints: 0.0,
            ribs: None,
            cores: vec![],
            skins: vec![Skin {
                name: "skin",
                layup: Layup { areal_mass: 0.5 },
                coverage: 1.0,
            }],
            strips: vec![],
        };
        let design = Design {
            wing: Wing {
                surface: surface(2.0, 0.25),
                x: 0.5,
                camber: 0.0,
                washout: 0.0,
            },
            tail: Tail {
                surface: surface(0.5, 0.2),
                dihedral: 0.0,
                fin: Some(surface(0.25, 0.2)),
                arm: 1.5,
                height: 0.0,
            },
            body: Body {
                length: 1.0,
                width: 0.1,
                height: 0.1,
                boom: Some(Boom {
                    count: 1,
                    length: 1.0,
                    front_diameter: 0.04,
                    rear_diameter: 0.04,
                }),
            },
            power: Power {
                motor: Motor {
                    mass: 0.0,
                    torque_constant: 0.0,
                },
                propeller: Propeller {
                    diameter: 0.0,
                    pitch: 0.0,
                },
                battery: Battery {
                    mass: 0.0,
                    voltage: 0.0,
                },
            },
        };
        let construction = Construction {
            wing: skinned.clone(),
            tail: skinned,
            body: BodyConstruction {
                cross_section: CrossSection::Box,
                shell: Layup { areal_mass: 1.0 },
                shell_joints: 0.0,
                fullness: 1.0,
                truss: None,
                formers: None,
                plates: vec![],
            },
            boom: Some(BoomConstruction {
                laminate: Solid {
                    density: 1600.0,
                    modulus: 50e9,
                    strength: 100e6,
                },
                wall: Gauge::Sized { minimum: 0.0 },
                core: Layup::default(),
            }),
            allowances: Allowances {
                glue: 0.05,
                landing_gear: 0.04,
                as_built: 1.1,
            },
        };
        (design, construction)
    }

    fn list(landing_factor: f64) -> MassList<f64> {
        let (design, construction) = aircraft();
        mass_list(
            &design,
            &construction,
            &requirements(landing_factor),
            50.0 / GRAVITY,
            &[],
        )
        .unwrap()
    }

    fn requirements(landing_factor: f64) -> LoadRequirements {
        LoadRequirements {
            manoeuvre_factor: 3.0,
            airspeed: 30.0,
            air_density: 1.2,
            gust_speed: 0.0,
            safety_factor: 1.5,
            landing_factor,
            wing_max_lift: 1.5,
            tail_max_lift: 0.75,
            max_tip_deflection: None,
        }
    }

    #[track_caller]
    fn assert_mass(list: &MassList<f64>, name: &str, expected: f64) {
        let item = list.items.iter().find(|item| item.name.0 == name).unwrap();
        let error = (item.mass - expected).abs();
        assert!(error < 1e-6, "{name}: {} is not {expected}", item.mass);
    }

    #[test]
    fn list_matches_hand_calculation() {
        let list = list(0.0);
        // Skins are 1.977 * 0.5 kg/m2 on 0.5, 0.1, and 0.05 m2.
        // Components come out 1.1 times as heavy as their parts and glue.
        assert_mass(&list, "wing skin", 0.49425 * 1.1);
        assert_mass(&list, "wing glue", 0.49425 * 0.05 * 1.1);
        assert_mass(&list, "horizontal tail skin", 0.09885 * 1.1);
        assert_mass(&list, "vertical tail skin", 0.049425 * 1.1);
        assert_mass(&list, "body shell", 0.4 * 1.1);
        assert_mass(&list, "body glue", 0.4 * 0.05 * 1.1);
        // The wing makes 150 N at 200 Pa, where the tail makes 150 Pa on 0.1 m2.
        // Ultimate is 22.5 N at 1 m, so t = 22.5 / (pi * 0.02^2 * 100e6) = 0.179 mm
        // and the boom weighs pi * 0.04 * t * 1600 = 36.0 g.
        assert_mass(&list, "boom", 0.0360);
        assert_mass(&list, "landing gear", 50.0 / GRAVITY * 0.04);
    }

    #[test]
    fn a_hard_landing_sizes_the_boom() {
        // The tail is 0.148275 * 1.05 * 1.1 kg. At 20 g it pulls 33.5893 N, or
        // 50.3840 N at ultimate.
        // The boom weighs 36.0 g * 50.3840 / 22.5 = 80.614 g.
        assert_mass(&list(20.0), "boom", 0.080614);
    }

    #[test]
    fn a_boom_must_be_described() {
        let (design, mut construction) = aircraft();
        construction.boom = None;
        let list = mass_list(&design, &construction, &requirements(0.0), 5.0, &[]);
        assert_eq!(list, Err(StructureError::BoomNotDescribed));
    }
}
