//! Turns outer dimensions, construction, and loads into a mass list.

mod beam;
mod body;
mod boom;
mod flex;
mod range;
mod section;
mod style;
mod surface;

pub(crate) use body::BodySizes;
pub use body::{BodyConstruction, CrossSection, Formers, Plate, PlateSize, Truss};
pub use boom::{BoomConstruction, boom_slope};
pub use flex::WingFlex;
pub use range::mass_range;
pub use section::{Core, SizedSkin, SkinSupport};
pub(crate) use style::SHEETING;
pub use style::{BodyStyle, Style, TailStyle, WingStyle};
pub(crate) use surface::{FOAM_CORE, RIBS, SPAR};
pub use surface::{
    Ribs, Skin, Spar, SparSection, Strip, SurfaceConstruction, SurfaceLoads, surface_items,
};

use crate::Scalar;
use crate::aero::Airfoil;
use crate::design::{Design, Surface, Tail};
use crate::loads::{GRAVITY, LoadRequirements};
use crate::mass::{MassItem, MassList};
use crate::structure::body::BodyLoads;

#[derive(Debug, Clone, PartialEq)]
pub struct Construction {
    pub wing: SurfaceConstruction,
    pub tail: SurfaceConstruction,
    pub body: BodyConstruction,
    /// Not read when the design has no boom.
    pub boom: BoomConstruction,
    pub allowances: Allowances,
}

/// Name of a line of the mass list.
pub(crate) const LANDING_GEAR: &str = "landing gear";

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
) -> MassList<T> {
    let zero = T::from(0.0);
    let allowances = construction.allowances;
    let wing_position = [design.wing.x, zero, zero];

    let wing = surface_items(
        "wing",
        &design.wing.surface,
        &design.wing.airfoil,
        &construction.wing,
        design.wing.skin,
        wing_loads(&design.wing.surface, requirements, takeoff_mass),
        wing_position,
    );
    let mut items = finished("wing", wing, allowances);

    let TailAndBoom { tail, boom, .. } =
        tail_and_boom(design, construction, requirements, takeoff_mass);
    let body_loads = body_loads(design, construction, requirements, takeoff_mass);
    items.extend(tail);

    let body = body::body_items(
        &design.body,
        &construction.body,
        &body_loads,
        design.wing.x,
        design.tail.arm,
    );
    items.extend(finished("body", body, allowances));
    items.extend(boom);
    if allowances.landing_gear > 0.0 {
        let mass = takeoff_mass * allowances.landing_gear;
        items.push(MassItem::calculated(LANDING_GEAR, mass, wing_position));
    }
    items.extend_from_slice(equipment);
    MassList { items }
}

/// The lines of the tail and of the boom, and the ultimate load on the rear end of the boom.
struct TailAndBoom<T> {
    tail: Vec<MassItem<T>>,
    tip_load: T,
    boom: Option<MassItem<T>>,
}

fn tail_and_boom<T: Scalar>(
    design: &Design<T>,
    construction: &Construction,
    requirements: &LoadRequirements<T>,
    takeoff_mass: T,
) -> TailAndBoom<T> {
    let limit = requirements.limit_loads(&design.wing.surface, takeoff_mass);
    let tail_x = design.wing.x + design.tail.arm;
    let tail = tail_items(
        &design.tail,
        construction,
        limit.tail_pressure,
        requirements.safety_factor,
        tail_x,
    );
    let tail_mass = tail.iter().map(|item| item.mass).sum();
    let tip_load = boom::tip_load(&design.tail, tail_mass, limit.tail_pressure, requirements);
    let boom = design.body.boom.as_ref().map(|boom| {
        let front = tail_x - boom.length;
        boom::boom_item(boom, &construction.boom, tip_load, front)
    });
    TailAndBoom {
        tail,
        tip_load,
        boom,
    }
}

fn body_loads<T: Scalar>(
    design: &Design<T>,
    construction: &Construction,
    requirements: &LoadRequirements<T>,
    takeoff_mass: T,
) -> BodyLoads<T> {
    let zero = T::from(0.0);
    let TailAndBoom {
        tail,
        tip_load,
        boom,
    } = tail_and_boom(design, construction, requirements, takeoff_mass);
    let tail_mass: T = tail.iter().map(|item| item.mass).sum();
    let limit = requirements.limit_loads(&design.wing.surface, takeoff_mass);
    let lift = limit.wing * requirements.safety_factor;
    let behind = tail_mass + boom.map_or(zero, |boom| boom.mass);
    let landing = requirements.landing_factor * GRAVITY * requirements.safety_factor;
    BodyLoads {
        // As if the wing had no weight of its own.
        wing: lift,
        gear: if construction.allowances.landing_gear > 0.0 {
            takeoff_mass * landing
        } else {
            zero
        },
        // The air pushes the tail down while the wing pulls the body up. The boom counts as if
        // all of it were at the tail.
        tail: tip_load + lift * behind / takeoff_mass,
    }
}

fn wing_loads<T: Scalar>(
    wing: &Surface<T>,
    requirements: &LoadRequirements<T>,
    takeoff_mass: T,
) -> SurfaceLoads<T> {
    SurfaceLoads {
        limit: requirements.limit_loads(wing, takeoff_mass).wing,
        safety_factor: requirements.safety_factor,
        max_tip_deflection: requirements.max_tip_deflection,
        bending_stiffness: requirements.wing_stiffness.bending,
    }
}

/// The lines of a vee tail, or of a horizontal tail and its fin, with the tail at `x`.
/// `pressure` is the limit load on each square metre.
fn tail_items<T: Scalar>(
    tail: &Tail<T>,
    construction: &Construction,
    pressure: T,
    safety_factor: f64,
    x: T,
) -> Vec<MassItem<T>> {
    let zero = T::from(0.0);
    let component = |name: &str, surface: &Surface<T>, height: T| {
        let loads = tail_loads(surface, pressure, safety_factor);
        let position = [x, zero, height];
        let parts = surface_items(
            name,
            surface,
            &Airfoil::generic(),
            &construction.tail,
            T::from(construction.tail.stock_skin()),
            loads,
            position,
        );
        finished(name, parts, construction.allowances)
    };
    let Some(fin) = &tail.fin else {
        return component("tail", &tail.surface, zero);
    };
    let mut items = component("horizontal tail", &tail.surface, zero);
    // A fin is one half of a surface that has twice its span.
    let doubled = Surface {
        span: fin.span * 2.0,
        ..*fin
    };
    let both_halves = component("vertical tail", &doubled, fin.span * 0.5);
    items.extend(both_halves.into_iter().map(|item| MassItem {
        mass: item.mass * 0.5,
        ..item
    }));
    items
}

fn tail_loads<T: Scalar>(surface: &Surface<T>, pressure: T, safety_factor: f64) -> SurfaceLoads<T> {
    SurfaceLoads {
        limit: pressure * surface.area(),
        safety_factor,
        max_tip_deflection: None,
        bending_stiffness: T::from(1.0),
    }
}

/// The wall that the mass list counts at the front of the boom, before it is built from stock.
pub(crate) fn needed_boom_wall(
    design: &Design<f64>,
    construction: &Construction,
    requirements: &LoadRequirements,
    takeoff_mass: f64,
) -> Option<f64> {
    let boom = design.body.boom.as_ref()?;
    let load = tail_and_boom(design, construction, requirements, takeoff_mass).tip_load;
    Some(boom::boom_wall(boom, &construction.boom, load))
}

/// The sizes in the body that the mass list counts.
pub(crate) fn sized_body(
    design: &Design<f64>,
    construction: &Construction,
    requirements: &LoadRequirements,
    takeoff_mass: f64,
) -> BodySizes<f64> {
    let loads = body_loads(design, construction, requirements, takeoff_mass);
    let (body, wing_x, arm) = (&design.body, design.wing.x, design.tail.arm);
    body::body_sizes(body, &construction.body, &loads, wing_x, arm)
}

/// The spar that the mass list counts for a tail surface, from the root to the tip.
pub(crate) fn tail_spar(
    surface: &Surface<f64>,
    construction: &SurfaceConstruction,
    pressure: f64,
    safety_factor: f64,
) -> Vec<SparSection<f64>> {
    let spar = construction.spar.as_ref().expect("every tail has a spar");
    let skin = construction.sized_skin.as_ref().map(|skin| {
        let thickness = construction.stock_skin();
        (skin, skin.second_moment(&Airfoil::generic(), thickness))
    });
    let loads = tail_loads(surface, pressure, safety_factor);
    surface::SizedSpar::new(spar, skin, surface, loads).sections()
}

/// The parts of a component and their glue, at the mass that the finished component has.
fn finished<T: Scalar>(
    component: &str,
    parts: Vec<MassItem<T>>,
    allowances: Allowances,
) -> Vec<MassItem<T>> {
    let parts = MassList { items: parts };
    let centre = parts.centre_of_gravity();
    let glue_mass = parts.total() * allowances.glue;
    let mut items = parts.items;
    if let Some(position) = centre.filter(|_| allowances.glue > 0.0) {
        let name = format!("{component} glue");
        items.push(MassItem::calculated(name, glue_mass, position));
    }
    for item in &mut items {
        item.mass *= allowances.as_built;
    }
    items
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{Battery, Body, Boom, Motor, Power, Propeller, Taper, Wing};
    use crate::loads::WingStiffness;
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
            foam_core: None,
            sized_skin: None,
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
                airfoil: Airfoil::generic(),
                x: 0.5,
                camber: 0.0,
                washout: 0.0,
                skin: 0.0,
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
                nose: Taper {
                    length: 0.2,
                    end: 0.5,
                },
                cone: Taper {
                    length: 0.6,
                    end: 0.5,
                },
                boom: Some(Boom {
                    count: 1,
                    length: 1.0,
                    front_diameter: 0.04,
                    rear_diameter: 0.04,
                }),
            },
            landing_gear: None,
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
                truss: None,
                formers: None,
                plates: vec![],
            },
            boom: BoomConstruction {
                laminate: Solid {
                    density: 1600.0,
                    modulus: 50e9,
                    strength: 100e6,
                },
                minimum_wall: 0.0,
            },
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
            wing_stiffness: WingStiffness::calculated(),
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
        // The shell is 0.4 m2, at 0.8 of the largest perimeter.
        assert_mass(&list, "body shell", 0.32 * 1.1);
        assert_mass(&list, "body glue", 0.32 * 0.05 * 1.1);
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
}
