//! Mass of a wing or a tail surface.

use serde::Serialize;

use crate::Scalar;
use crate::aero::Airfoil;
use crate::design::Surface;
use crate::loads::{larger, smaller};
use crate::mass::MassItem;
use crate::material::{Layup, Solid};
use crate::structure::beam::{HalfSpan, Station};
use crate::structure::section::{Section, ShapedSkin};
use crate::structure::{Core, SizedSkin};

/// Two caps that taper with the load, joined by a web, from the root to the tip.
#[derive(Debug, Clone, PartialEq)]
pub struct Spar {
    pub caps: Solid,
    /// Area of one cap where the loads need less, the smallest that can be bought or built.
    pub minimum_cap_area: f64,
    /// Distance between cap centres, divided by the airfoil thickness.
    pub depth_ratio: f64,
    /// Its strength is the shear strength.
    pub web_laminate: Solid,
    pub web_shear_modulus: f64,
    /// Between the two halves of the web laminate.
    pub web_core: Option<Core>,
    /// Thickness of all web laminate together where the loads need less.
    pub minimum_web_thickness: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ribs {
    /// Distance from one rib to the next.
    pub spacing: f64,
    pub layup: Layup,
    /// Share of the airfoil section that is not cut away.
    pub solid_fraction: f64,
}

/// A covering that carries no load, on part of the outside of the surface.
#[derive(Debug, Clone, PartialEq)]
pub struct Skin {
    pub name: &'static str,
    pub layup: Layup,
    /// Share of the wetted area.
    pub coverage: f64,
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
    /// Density of the foam that fills the airfoil section.
    pub foam_core: Option<f64>,
    /// The skin that may carry bending. `skins` only add mass.
    pub sized_skin: Option<SizedSkin>,
    pub skins: Vec<Skin>,
    pub strips: Vec<Strip>,
}

impl SurfaceConstruction {
    /// Thickness of the sized skin where nothing else sets it.
    pub fn stock_skin(&self) -> f64 {
        self.sized_skin.map_or(0.0, |skin| skin.stock_thickness)
    }

    /// The sized skin on an airfoil whose camber and thickness are divided by chord.
    pub fn shaped_skin<T: Scalar>(
        &self,
        airfoil: &Airfoil,
        proportions: [T; 2],
        skin_thickness: T,
    ) -> Option<ShapedSkin<'_, T>> {
        let skin = self.sized_skin.as_ref()?;
        Some(skin.on(airfoil, proportions, skin_thickness))
    }
}

/// Loads on a surface, both halves together.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceLoads<T> {
    pub limit: T,
    pub safety_factor: f64,
    /// Largest tip deflection at limit load, divided by the semispan.
    pub max_tip_deflection: Option<f64>,
    /// Stiffness of the surface divided by what the formulas give for the same parts.
    pub bending_stiffness: T,
    /// The same for the load at which it fails.
    pub strength: T,
}

/// Parts of a surface, as its lines in the mass list name them after the surface.
pub(crate) const SPAR: &str = "spar";
pub(crate) const RIBS: &str = "ribs";
pub(crate) const FOAM_CORE: &str = "foam core";

/// Centre of the airfoil section behind the quarter chord, divided by chord.
const SECTION_CENTRE: f64 = 0.17;
/// Of a part that covers the whole chord.
const MID_CHORD: f64 = 0.25;

/// How much further than the formulas ask the caps run towards the tip, divided by the width of
/// the skin. A cap that gets thinner hands its load to the skin beside it, and the skin needs this
/// length to spread it. Chosen from wings in CalculiX.
const CAP_OVERLAP: f64 = 0.15;

/// Mass items for a surface with its quarter chord at `quarter_chord`. `skin` is the
/// [`SurfaceConstruction::shaped_skin`] of its construction.
pub fn surface_items<T: Scalar>(
    component: &str,
    surface: &Surface<T>,
    airfoil: &Airfoil,
    construction: &SurfaceConstruction,
    skin: Option<ShapedSkin<T>>,
    loads: SurfaceLoads<T>,
    quarter_chord: [T; 3],
) -> Vec<MassItem<T>> {
    let chord = surface.mean_chord();
    let item = |part: &str, mass: T, aft_of_quarter_chord: f64| {
        let [x, y, z] = quarter_chord;
        let position = [x + chord * aft_of_quarter_chord, y, z];
        MassItem::calculated(format!("{component} {part}"), mass, position)
    };

    let mut items = Vec::new();
    if let Some(spar) = &construction.spar {
        let mass = SizedSpar::new(spar, skin, surface, loads).mass();
        items.push(item(SPAR, mass, 0.0));
        if construction.spar_joints > 0.0 {
            // The skin is cut where the wing comes apart, so a joint carries what a spar
            // without skin does.
            let alone = SizedSpar::new(spar, None, surface, loads).mass();
            items.push(item("joints", alone * construction.spar_joints, 0.0));
        }
    }
    if let Some(ribs) = &construction.ribs {
        let count = count_at_spacing(surface.span, ribs.spacing);
        let mass =
            section_area(surface, airfoil) * count * ribs.layup.areal_mass * ribs.solid_fraction;
        items.push(item(RIBS, mass, SECTION_CENTRE));
    }
    if let Some(density) = construction.foam_core {
        let mass = section_area(surface, airfoil) * surface.span * density;
        items.push(item(FOAM_CORE, mass, SECTION_CENTRE));
    }
    if let Some(ShapedSkin {
        skin, thickness, ..
    }) = skin
    {
        let mass = wetted_area(surface) * skin.areal_mass(thickness) * skin.coverage;
        items.push(item(skin.name, mass, MID_CHORD));
    }
    for skin in &construction.skins {
        let mass = wetted_area(surface) * skin.layup.areal_mass * skin.coverage;
        items.push(item(skin.name, mass, MID_CHORD));
    }
    for strip in &construction.strips {
        let mass = surface.span * strip.linear_mass;
        items.push(item(strip.name, mass, MID_CHORD));
    }
    items
}

/// Ribs or formers at each `spacing` along `length`, and one more at the end. The count is
/// not rounded, so that the mass has a gradient.
pub(super) fn count_at_spacing<T: Scalar>(length: T, spacing: f64) -> T {
    length / spacing + 1.0
}

/// Airfoil section area, averaged over the span.
fn section_area<T: Scalar>(surface: &Surface<T>, airfoil: &Airfoil) -> T {
    let (root, tip) = (surface.root_chord, surface.tip_chord);
    let mean_square_chord = (root * root + root * tip + tip * tip) / 3.0;
    mean_square_chord * surface.thickness_ratio * airfoil.fullness
}

/// A spar at one distance from the root.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct SparSection<T> {
    /// 0 at the root and 1 at the tip.
    pub fraction: f64,
    /// Distance between the caps.
    pub depth: T,
    /// Of one cap.
    pub cap_area: T,
    /// Of all web laminate together.
    pub web_thickness: T,
    /// Greatest strain of the skin in compression. `None` for a skin that carries no bending.
    pub skin_strain: Option<T>,
    /// Greatest shear stress of the web.
    pub web_stress: T,
    /// The lift at which the first part fails here by the formulas alone, divided by the ultimate
    /// lift. `None` at the tip, which carries nothing.
    pub strength: Option<T>,
}

/// A spar sized for the loads on it, with or without a skin that helps.
pub(super) struct SizedSpar<'a, T> {
    spar: &'a Spar,
    skin: Option<ShapedSkin<'a, T>>,
    surface: &'a Surface<T>,
    safety_factor: f64,
    /// See [`SurfaceLoads::strength`].
    strength_ratio: T,
    limit: HalfSpan<T>,
    /// Tip deflection at limit load of a spar that is only strong enough.
    deflection: T,
    /// How many times as stiff the spar must be for the limit on its tip deflection.
    stiffening: T,
}

impl<'a, T: Scalar> SizedSpar<'a, T> {
    pub fn new(
        spar: &'a Spar,
        skin: Option<ShapedSkin<'a, T>>,
        surface: &'a Surface<T>,
        loads: SurfaceLoads<T>,
    ) -> Self {
        let zero = T::from(0.0);
        let mut sized = Self {
            spar,
            skin,
            surface,
            safety_factor: loads.safety_factor,
            strength_ratio: loads.strength,
            limit: HalfSpan::new(surface, loads.limit),
            deflection: zero,
            stiffening: T::from(1.0),
        };
        sized.deflection = sized.limit.tip_deflection(|station| {
            let area = sized.strong_enough(station);
            sized.section(station).stiffness(area)
        }) / loads.bending_stiffness;
        if let Some(fraction) = loads.max_tip_deflection {
            let share = sized.deflection / (sized.limit.length * fraction);
            sized.stiffening = larger(sized.stiffening, share);
        }
        sized
    }

    fn section(&self, station: &Station<T>) -> Section<T> {
        let chord = self.surface.chord_at(station.fraction);
        let thickness = chord * self.surface.thickness_ratio;
        Section::new(self.spar, self.skin.as_ref(), chord, thickness)
    }

    /// Bending moment that the caps and the skin must carry without breaking. Where they work
    /// together, it is the one a little closer to the root.
    fn ultimate_moment(&self, station: &Station<T>) -> T {
        let chord = self.surface.chord_at(station.fraction);
        let width = match self.skin {
            Some(own) if own.skin.greatest_strain(chord).is_some() => own.skin.coverage,
            _ => 0.0,
        };
        (station.moment + station.shear * chord * (width * CAP_OVERLAP)) * self.safety_factor
    }

    /// Area of one cap that carries the loads.
    fn strong_enough(&self, station: &Station<T>) -> T {
        let moment = self.ultimate_moment(station) / self.strength_ratio;
        let area = self.section(station).cap_area_for_moment(moment);
        larger(area, T::from(self.spar.minimum_cap_area))
    }

    /// At limit load.
    pub fn tip_deflection(&self) -> T {
        self.deflection / self.stiffening
    }

    /// From the root to the tip.
    pub fn sections(&self) -> Vec<SparSection<T>> {
        let stations = self.limit.stations.iter();
        stations.map(|station| self.sized(station)).collect()
    }

    /// Of both sides.
    fn mass(&self) -> T {
        let Spar {
            caps,
            web_laminate,
            web_core,
            ..
        } = self.spar;
        let core_mass = web_core.map_or(0.0, |core| core.areal_mass());
        let half = self.limit.integrate(|station| {
            let part = self.sized(station);
            let web = (part.web_thickness * web_laminate.density + core_mass) * part.depth;
            part.cap_area * caps.density * 2.0 + web
        });
        half * 2.0
    }

    fn sized(&self, station: &Station<T>) -> SparSection<T> {
        let section = self.section(station);
        // More stiffness everywhere, by the same factor, brings the tip to its limit. A pointed
        // tip has no stiffness, and keeps `least`.
        let least = self.strong_enough(station);
        let area = section.cap_area_for_stiffness(section.stiffness(least) * self.stiffening);
        let cap_area = larger(area, least);
        let web_stress = self.web_stress(section.depth);
        let needed_web = station.shear * self.safety_factor / section.depth / web_stress;
        let web_thickness = larger(
            needed_web / self.strength_ratio,
            T::from(self.spar.minimum_web_thickness),
        );
        let moment = self.ultimate_moment(station);
        let chord = self.surface.chord_at(station.fraction);
        SparSection {
            fraction: station.fraction,
            depth: section.depth,
            cap_area,
            web_thickness,
            skin_strain: self.skin.and_then(|own| own.skin.greatest_strain(chord)),
            web_stress,
            strength: (moment.re() > 0.0).then(|| {
                let bending = section.greatest_moment(cap_area) / moment;
                smaller(bending, web_thickness / needed_web)
            }),
        }
    }

    /// Greatest shear stress of the web, at which it breaks or buckles.
    fn web_stress(&self, depth: T) -> T {
        let Solid {
            modulus, strength, ..
        } = self.spar.web_laminate;
        let strength = T::from(strength);
        self.spar.web_core.map_or(strength, |core| {
            smaller(strength, core.web_buckling_stress(modulus, depth))
        })
    }
}

/// Outside area of both sides. Raymer, Aircraft Design, equation 7.12.
fn wetted_area<T: Scalar>(surface: &Surface<T>) -> T {
    surface.area() * (surface.thickness_ratio * 0.52 + 1.977)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::structure::SkinSupport;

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
        bending_stiffness: 1.0,
        strength: 1.0,
    };
    const CARBON: Solid = Solid {
        density: 1600.0,
        modulus: 100e9,
        strength: 500e6,
    };

    fn caps(minimum: f64) -> Spar {
        Spar {
            caps: CARBON,
            minimum_cap_area: minimum,
            depth_ratio: 1.0,
            web_laminate: Solid {
                density: 0.0,
                ..CARBON
            },
            web_shear_modulus: 1e9,
            web_core: None,
            minimum_web_thickness: 0.0,
        }
    }

    fn mass_within_deflection(spar: &Spar, max_tip_deflection: f64) -> f64 {
        let loads = SurfaceLoads {
            max_tip_deflection: Some(max_tip_deflection),
            ..LOADS
        };
        spar_mass(spar, None, &WING, loads)
    }

    fn spar_mass(
        spar: &Spar,
        skin: Option<ShapedSkin<f64>>,
        surface: &Surface<f64>,
        loads: SurfaceLoads<f64>,
    ) -> f64 {
        SizedSpar::new(spar, skin, surface, loads).mass()
    }

    #[test]
    fn light_loads_leave_the_thinnest_caps() {
        // Four caps of 1 mm2 over 1 m at 1600 kg/m3 weigh 6.4 g.
        let light = SurfaceLoads {
            limit: 1.0,
            ..LOADS
        };
        let mass = spar_mass(&caps(1e-6), None, &WING, light);
        assert!((mass - 0.0064).abs() < 1e-9, "{mass}");
    }

    #[test]
    fn sized_cap_mass_matches_hand_calculation() {
        // Cap force is 1.5 M / 0.02 m. The integral of M over the half is half the
        // second moment of the load: 100 N * (1/3 + 1/4) / 2 / 2 = 14.583 N m2.
        // Mass = 4 caps * 1600 * 1.5 * 14.583 / (0.02 * 500e6) = 14.0 g.
        let mass = spar_mass(&caps(0.0), None, &WING, LOADS);
        assert!((mass - 0.0140).abs() < 0.0001, "{mass}");
    }

    #[test]
    fn deflection_limit_sizes_the_caps() {
        // At constant stress the curvature is constant: 2 * 500 MPa / 1.5 divided
        // by 100 GPa and 0.02 m is 0.3333 per metre, which moves the tip 166.7 mm.
        // A 50 mm limit needs 3.333 times the 14.0 g that strength needs.
        let strong_enough = spar_mass(&caps(0.0), None, &WING, LOADS);
        let mass = mass_within_deflection(&caps(0.0), 0.050);
        assert!((mass - 0.0467).abs() < 0.0004, "{mass}");
        assert_eq!(mass_within_deflection(&caps(0.0), 0.2), strong_enough);
    }

    /// A wing of constant chord carries the shear of 0.15 x 0.1 m on top of its bending moment.
    #[test]
    fn caps_that_work_with_a_skin_run_further_out() {
        let skin = SizedSkin {
            name: "skin",
            laminate: CARBON,
            shear_modulus: 1e9,
            support: SkinSupport::Foam {
                wrinkling_stress: 200e6,
            },
            coverage: 0.5,
            stock_thickness: 0.0,
        };
        let spar = caps(0.0);
        // Takes none of the load.
        let thin = skin.on(&Airfoil::generic(), [0.0, 0.1], 0.0);
        let with_skin = SizedSpar::new(&spar, Some(thin), &WING, LOADS);
        let alone = SizedSpar::new(&spar, None, &WING, LOADS);
        for station in &with_skin.limit.stations {
            let needed = 1.5 * (station.moment + 0.015 * station.shear);
            assert!((with_skin.ultimate_moment(station) - needed).abs() < 1e-9);
            assert!((alone.ultimate_moment(station) - 1.5 * station.moment).abs() < 1e-9);
        }
    }

    /// The skin alone has 50 GPa * 0.275387 * 0.2 * 0.02^2 * 0.0002 = 220.3 N m2, and the tip
    /// moves 50.3 mm. Half of that takes caps with as much stiffness again, of 11.02 mm2.
    #[test]
    fn caps_add_the_stiffness_that_the_skin_lacks() {
        let skin = SizedSkin {
            name: "skin",
            laminate: Solid {
                modulus: 50e9,
                strength: 250e6,
                ..CARBON
            },
            support: SkinSupport::Foam {
                wrinkling_stress: 250e6,
            },
            shear_modulus: 4e9,
            coverage: 1.0,
            stock_thickness: 0.0002,
        };
        let shaped = skin.on(&Airfoil::generic(), [0.0, 0.1], 0.0002);
        let mass = |max_tip_deflection| {
            let loads = SurfaceLoads {
                max_tip_deflection,
                ..LOADS
            };
            spar_mass(&caps(0.0), Some(shaped), &WING, loads)
        };
        let stiff = mass(Some(0.0503 / 2.0));
        assert_eq!(mass(None), 0.0);
        assert!((stiff - 0.0705).abs() < 0.0005, "{stiff}");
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
        let mass = spar_mass(&caps(1e-6), None, &pointed, loads);
        assert!(mass.is_finite() && mass > 0.0);
    }

    #[test]
    fn web_mass_matches_hand_calculation() {
        let mass = |minimum_web_thickness, web_core| {
            let spar = Spar {
                caps: Solid {
                    density: 0.0,
                    ..CARBON
                },
                minimum_cap_area: 1e-6,
                depth_ratio: 1.0,
                web_laminate: Solid {
                    strength: 50e6,
                    ..CARBON
                },
                web_shear_modulus: 1e9,
                web_core,
                minimum_web_thickness,
            };
            spar_mass(&spar, None, &WING, LOADS)
        };
        // At the thinnest 1 mm: 1.6 kg/m2 over 0.02 m by 2 m.
        assert!((mass(1e-3, None) - 0.064).abs() < 1e-9);
        // A core of 1.5 mm at 140 kg/m3 adds 0.21 kg/m2 to the same area.
        let core = Core {
            density: 140.0,
            thickness: 0.0015,
        };
        assert!((mass(1e-3, Some(core)) - 0.0724).abs() < 1e-9);
        // Sized: t h = 1.5 V / strength, and the integral of V is the root moment.
        // Laminate 2 * 1600 * 1.5 * 46.22 / 50e6 = 4.437 g.
        let sized = mass(0.0, None);
        assert!((sized - 0.004437).abs() < 1e-5, "{sized}");
        // A core of 0.1 mm lets the web buckle at 5.35 * pi^2 * 100 GPa * 0.0001^2 / 4 / 0.02^2
        // = 33.0 MPa, before its strength of 50 MPa. The core weighs nothing here.
        let thin = Core {
            density: 0.0,
            thickness: 0.0001,
        };
        let held = mass(0.0, Some(thin));
        assert!((held / sized - 50.0 / 33.0).abs() < 1e-3, "{held}");
    }

    #[test]
    fn tapered_ribs_use_the_mean_square_chord() {
        // Chords of 0.3 and 0.1 m: (0.09 + 0.03 + 0.01) / 3 = 0.04333 m2.
        let tapered = Surface {
            root_chord: 0.3,
            tip_chord: 0.1,
            ..WING
        };
        assert!((section_area(&tapered, &Airfoil::generic()) - 0.04333 * 0.1 * 0.685).abs() < 1e-6);
    }

    #[test]
    fn ribs_foam_and_skin_match_hand_calculation() {
        let construction = SurfaceConstruction {
            spar: None,
            spar_joints: 0.0,
            ribs: Some(Ribs {
                spacing: 0.2,
                layup: Layup::sheet(160.0, 0.002),
                solid_fraction: 0.5,
            }),
            foam_core: Some(15.0),
            sized_skin: None,
            skins: vec![Skin {
                name: "covering",
                layup: Layup { areal_mass: 0.06 },
                coverage: 1.0,
            }],
            strips: vec![],
        };
        let items = surface_items(
            "wing",
            &WING,
            &Airfoil::generic(),
            &construction,
            None,
            LOADS,
            [0.0; 3],
        );
        // Rib: 0.68508 * 0.02 * 0.2 = 2.7403e-3 m2, times 0.32 kg/m2, times 11, times half.
        assert!((items[0].mass - 4.823e-3).abs() < 1e-6);
        // Foam: 2.7403e-3 m2 over 2 m at 15 kg/m3.
        assert!((items[1].mass - 82.21e-3).abs() < 1e-6);
        // Covering: 0.4 m2 * 2.029 * 0.06 kg/m2.
        assert!((items[2].mass - 48.70e-3).abs() < 1e-5);
    }
}
