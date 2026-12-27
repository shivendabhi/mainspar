//! Mass of a wing or a tail surface.

use crate::Scalar;
use crate::design::Surface;
use crate::loads::larger;
use crate::mass::{Basis, MassItem};
use crate::material::{Layup, Solid};
use crate::structure::beam::{HalfSpan, Station};

/// Section area of a NACA four-digit airfoil, divided by thickness times chord.
const AIRFOIL_FULLNESS: f64 = 0.685;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Gauge {
    /// Set by the loads, but no thinner than can be bought or built.
    Sized { minimum: f64 },
    /// Read from a drawing.
    Fixed(f64),
}

impl Gauge {
    pub(super) fn thickness<T: Scalar>(self, required: T) -> T {
        match self {
            Self::Sized { minimum } => larger(required, T::from(minimum)),
            Self::Fixed(thickness) => T::from(thickness),
        }
    }
}

/// Two caps that taper with the load, joined by a web, from the root to the tip.
#[derive(Debug, Clone, PartialEq)]
pub struct Spar {
    pub caps: Solid,
    /// Area of one cap.
    pub cap_area: Gauge,
    /// Distance between cap centres, divided by the airfoil thickness.
    pub depth_ratio: f64,
    pub web_core: Layup,
    /// Its strength is the shear strength.
    pub web_laminate: Solid,
    /// Thickness of all web laminate together.
    pub web_thickness: Gauge,
    /// The web runs from the root to this fraction of the semispan.
    pub web_reach: f64,
}

/// How many ribs or formers there are.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Pitch {
    /// Read from a drawing. A fin gets half of its ribs.
    Count(f64),
    /// One at each of these distances, and one more at the end.
    Every(f64),
}

impl Pitch {
    /// Not rounded, so that the mass has a gradient.
    pub(super) fn count<T: Scalar>(self, length: T) -> T {
        match self {
            Self::Count(count) => T::from(count),
            Self::Every(distance) => length / distance + 1.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ribs {
    pub pitch: Pitch,
    pub layup: Layup,
    /// Share of the airfoil section that is not cut away.
    pub solid_fraction: f64,
}

/// A covering on part of the outside of the surface.
#[derive(Debug, Clone, PartialEq)]
pub struct Skin {
    pub name: &'static str,
    pub layup: Layup,
    /// Share of the wetted area.
    pub coverage: f64,
}

/// Material that fills part of the airfoil section, such as foam or solid edges.
#[derive(Debug, Clone, PartialEq)]
pub struct Core {
    pub name: &'static str,
    pub density: f64,
    /// Share of the section area.
    pub fill: f64,
}

/// A part of constant section that runs from tip to tip.
#[derive(Debug, Clone, PartialEq)]
pub struct Strip {
    pub name: &'static str,
    /// Mass for each metre of span.
    pub linear_mass: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceConstruction {
    pub spar: Option<Spar>,
    /// Joiners and overlaps, divided by the spar mass.
    pub spar_joints: f64,
    pub ribs: Option<Ribs>,
    pub cores: Vec<Core>,
    pub skins: Vec<Skin>,
    pub strips: Vec<Strip>,
}

/// Loads on a surface, both halves together.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceLoads<T> {
    pub limit: T,
    pub safety_factor: f64,
    /// Largest tip deflection at limit load, divided by the semispan.
    pub max_tip_deflection: Option<f64>,
}

/// Outside area of both sides. Raymer, Aircraft Design, equation 7.12.
pub fn wetted_area<T: Scalar>(surface: &Surface<T>) -> T {
    surface.area() * (surface.thickness_ratio * 0.52 + 1.977)
}

/// Mass items for a surface with its quarter chord at `quarter_chord`.
pub fn surface_items<T: Scalar>(
    component: &str,
    surface: &Surface<T>,
    construction: &SurfaceConstruction,
    loads: SurfaceLoads<T>,
    quarter_chord: [T; 3],
) -> Vec<MassItem<T>> {
    let chord = surface.mean_chord();
    let item = |part: &str, mass: T, aft_of_quarter_chord: f64| {
        let [x, y, z] = quarter_chord;
        MassItem {
            name: format!("{component} {part}").into(),
            mass,
            position: [x + chord * aft_of_quarter_chord, y, z],
            basis: Basis::Calculated,
        }
    };

    let mut items = Vec::new();
    if let Some(spar) = &construction.spar {
        let mass = spar_mass(spar, surface, loads);
        items.push(item("spar", mass, 0.0));
        if construction.spar_joints > 0.0 {
            items.push(item("spar joints", mass * construction.spar_joints, 0.0));
        }
    }
    if let Some(ribs) = &construction.ribs {
        let count = ribs.pitch.count(surface.span);
        let mass = section_area(surface) * count * ribs.layup.areal_mass * ribs.solid_fraction;
        items.push(item("ribs", mass, 0.17));
    }
    for core in &construction.cores {
        let mass = section_area(surface) * surface.span * core.density * core.fill;
        items.push(item(core.name, mass, 0.17));
    }
    for skin in &construction.skins {
        let mass = wetted_area(surface) * skin.layup.areal_mass * skin.coverage;
        items.push(item(skin.name, mass, 0.25));
    }
    for strip in &construction.strips {
        let mass = surface.span * strip.linear_mass;
        items.push(item(strip.name, mass, 0.25));
    }
    items
}

/// Airfoil section area, averaged over the span.
fn section_area<T: Scalar>(surface: &Surface<T>) -> T {
    let (root, tip) = (surface.root_chord, surface.tip_chord);
    let mean_square_chord = (root * root + root * tip + tip * tip) / 3.0;
    mean_square_chord * surface.thickness_ratio * AIRFOIL_FULLNESS
}

/// Mass of the spar on both sides.
fn spar_mass<T: Scalar>(spar: &Spar, surface: &Surface<T>, loads: SurfaceLoads<T>) -> T {
    let Spar {
        caps,
        cap_area,
        depth_ratio,
        web_core,
        web_laminate,
        web_thickness,
        web_reach,
    } = *spar;
    let limit = HalfSpan::new(surface, loads.limit);
    let max_deflection = loads
        .max_tip_deflection
        .map(|fraction| limit.length * fraction);
    let depth = |station: &Station<T>| {
        surface.chord_at(station.fraction) * surface.thickness_ratio * depth_ratio
    };
    let strong_enough = |station: &Station<T>| {
        let force = station.moment * loads.safety_factor / depth(station);
        cap_area.thickness(force / caps.strength)
    };
    let mut stiffening = T::from(1.0);
    if let (Some(max), Gauge::Sized { .. }) = (max_deflection, cap_area) {
        let deflection = limit.tip_deflection(|station| {
            strong_enough(station) * depth(station).powi(2) * 0.5 * caps.modulus
        });
        stiffening = larger(stiffening, deflection / max);
    }
    let cap_mass = |station: &Station<T>| strong_enough(station) * stiffening * caps.density * 2.0;
    let web_mass = |station: &Station<T>| {
        let web_shear = station.shear * loads.safety_factor / depth(station);
        let web = web_thickness.thickness(web_shear / web_laminate.strength) * web_laminate.density
            + web_core.areal_mass;
        web * depth(station)
    };
    let half = limit.integrate(1.0, cap_mass) + limit.integrate(web_reach, web_mass);
    half * 2.0
}

#[cfg(test)]
mod tests {
    use super::*;

    const WING: Surface<f64> = Surface {
        span: 2.0,
        root_chord: 0.2,
        tip_chord: 0.2,
        thickness_ratio: 0.1,
    };
    const LOADS: SurfaceLoads<f64> = SurfaceLoads {
        limit: 200.0,
        safety_factor: 1.5,
        max_tip_deflection: None,
    };
    const CARBON: Solid = Solid {
        density: 1600.0,
        modulus: 100e9,
        strength: 500e6,
    };

    fn caps(minimum: f64) -> Spar {
        Spar {
            caps: CARBON,
            cap_area: Gauge::Sized { minimum },
            depth_ratio: 1.0,
            web_core: Layup::default(),
            web_laminate: CARBON,
            web_thickness: Gauge::Fixed(0.0),
            web_reach: 1.0,
        }
    }

    fn mass_within_deflection(spar: &Spar, max_tip_deflection: f64) -> f64 {
        let loads = SurfaceLoads {
            max_tip_deflection: Some(max_tip_deflection),
            ..LOADS
        };
        spar_mass(spar, &WING, loads)
    }

    #[test]
    fn light_loads_leave_the_thinnest_caps() {
        // Four caps of 1 mm2 over 1 m at 1600 kg/m3 weigh 6.4 g.
        let light = SurfaceLoads {
            limit: 1.0,
            ..LOADS
        };
        let mass = spar_mass(&caps(1e-6), &WING, light);
        assert!((mass - 0.0064).abs() < 1e-9, "{mass}");
    }

    #[test]
    fn sized_cap_mass_matches_hand_calculation() {
        // Cap force is 1.5 M / 0.02 m. The integral of M over the half is half the
        // second moment of the load: 100 N * (1/3 + 1/4) / 2 / 2 = 14.583 N m2.
        // Mass = 4 caps * 1600 * 1.5 * 14.583 / (0.02 * 500e6) = 14.0 g.
        let mass = spar_mass(&caps(0.0), &WING, LOADS);
        assert!((mass - 0.0140).abs() < 0.0001, "{mass}");
    }

    #[test]
    fn deflection_limit_sizes_the_caps() {
        // At constant stress the curvature is constant: 2 * 500 MPa / 1.5 divided
        // by 100 GPa and 0.02 m is 0.3333 per metre, which moves the tip 166.7 mm.
        // A 50 mm limit needs 3.333 times the 14.0 g that strength needs.
        let strong_enough = spar_mass(&caps(0.0), &WING, LOADS);
        let mass = mass_within_deflection(&caps(0.0), 0.050);
        assert!((mass - 0.0467).abs() < 0.0004, "{mass}");
        assert_eq!(mass_within_deflection(&caps(0.0), 0.2), strong_enough);
    }

    #[test]
    fn a_pointed_tip_still_has_a_mass() {
        let pointed = Surface {
            tip_chord: 0.0,
            ..WING
        };
        let loads = SurfaceLoads {
            max_tip_deflection: Some(0.01),
            ..LOADS
        };
        let mass = spar_mass(&caps(1e-6), &pointed, loads);
        assert!(mass.is_finite() && mass > 0.0);
    }

    #[test]
    fn web_mass_matches_hand_calculation() {
        let mass = |web_reach, web_thickness| {
            let spar = Spar {
                caps: Solid {
                    density: 0.0,
                    ..CARBON
                },
                cap_area: Gauge::Fixed(1e-6),
                depth_ratio: 1.0,
                web_core: Layup { areal_mass: 0.5 },
                web_laminate: Solid {
                    strength: 50e6,
                    ..CARBON
                },
                web_thickness,
                web_reach,
            };
            spar_mass(&spar, &WING, LOADS)
        };
        // Fixed at 1 mm: (1.6 + 0.5) kg/m2 over 0.02 m by 2 m, then half of that span.
        assert!((mass(1.0, Gauge::Fixed(1e-3)) - 0.084).abs() < 1e-9);
        assert!((mass(0.5, Gauge::Fixed(1e-3)) - 0.042).abs() < 1e-9);
        // Sized: t h = 1.5 V / strength, and the integral of V is the root moment.
        // Laminate 2 * 1600 * 1.5 * 46.22 / 50e6 = 4.437 g, and core 20 g.
        let sized = mass(1.0, Gauge::Sized { minimum: 0.0 });
        assert!((sized - 0.024437).abs() < 1e-5, "{sized}");
    }

    #[test]
    fn tapered_ribs_use_the_mean_square_chord() {
        // Chords of 0.3 and 0.1 m: (0.09 + 0.03 + 0.01) / 3 = 0.04333 m2.
        let tapered = Surface {
            root_chord: 0.3,
            tip_chord: 0.1,
            ..WING
        };
        assert!((section_area(&tapered) - 0.04333 * 0.1 * 0.685).abs() < 1e-6);
    }

    #[test]
    fn ribs_foam_and_skin_match_hand_calculation() {
        let construction = SurfaceConstruction {
            spar: None,
            spar_joints: 0.0,
            ribs: Some(Ribs {
                pitch: Pitch::Every(0.2),
                layup: Layup::sheet(160.0, 0.002),
                solid_fraction: 0.5,
            }),
            cores: vec![Core {
                name: "foam",
                density: 30.0,
                fill: 0.5,
            }],
            skins: vec![Skin {
                name: "covering",
                layup: Layup { areal_mass: 0.06 },
                coverage: 1.0,
            }],
            strips: vec![],
        };
        let items = surface_items("wing", &WING, &construction, LOADS, [0.0; 3]);
        // Rib: 0.685 * 0.02 * 0.2 = 2.74e-3 m2, times 0.32 kg/m2, times 11, times half.
        assert!((items[0].mass - 4.822e-3).abs() < 1e-6);
        // Foam: half of 2.74e-3 m2 over 2 m at 30 kg/m3.
        assert!((items[1].mass - 82.2e-3).abs() < 1e-6);
        // Covering: 0.4 m2 * 2.029 * 0.06 kg/m2.
        assert!((items[2].mass - 48.70e-3).abs() < 1e-5);
    }
}
