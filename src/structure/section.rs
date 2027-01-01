//! What carries the bending of a wing or tail at one distance from the root.

use std::f64::consts::PI;

use crate::Scalar;
use crate::aero::Airfoil;
use crate::loads::{larger, smaller};
use crate::material::Solid;
use crate::structure::Spar;

/// Skin whose thickness is a dimension of the design, from the leading edge backwards.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SizedSkin {
    pub name: &'static str,
    pub laminate: Solid,
    /// In the plane of the skin.
    pub shear_modulus: f64,
    pub support: SkinSupport,
    /// Share of the wetted area.
    pub coverage: f64,
    /// Thickness of all laminate together, where nothing else sets it.
    pub stock_thickness: f64,
}

/// A skin at its place on an airfoil.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShapedSkin<'a, T> {
    pub skin: &'a SizedSkin,
    /// Of all laminate together.
    pub thickness: T,
    /// Second moment of area of both sides around the chord line, for a chord and an airfoil
    /// thickness of one.
    pub(super) second_moment: T,
    /// How far the upper side gets from the line that the section bends around, divided by the
    /// airfoil thickness.
    pub(super) reach: T,
}

/// What keeps a skin from buckling when the wing bends.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SkinSupport {
    /// Foam behind all of it. The skin wrinkles at this stress.
    Foam { wrinkling_stress: f64 },
    /// Ribs, with half of the laminate on each side of a core.
    SandwichOnRibs { core: Core, spacing: f64 },
    /// Only ribs. The skin buckles early, and leaves the bending to the spar.
    RibsOnly,
}

/// A light sheet between two faces, which adds no stiffness of its own.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Core {
    pub density: f64,
    pub thickness: f64,
}

impl Core {
    pub(super) fn areal_mass(&self) -> f64 {
        self.density * self.thickness
    }

    /// Bending stiffness of a plate with faces of this modulus, for each unit of width and
    /// of face thickness. Face thickness is that of both faces together.
    fn plate_stiffness(&self, modulus: f64) -> f64 {
        modulus * self.thickness.powi(2) / 4.0
    }

    /// Stress at which a long sandwich web buckles in shear, with simply supported edges.
    /// Timoshenko and Gere, Theory of Elastic Stability, section 9.7.
    pub(super) fn web_buckling_stress<T: Scalar>(&self, modulus: f64, depth: T) -> T {
        const LONG_PLATE: f64 = 5.35;
        depth.powi(-2) * (LONG_PLATE * PI.powi(2) * self.plate_stiffness(modulus))
    }
}

/// Stress at which skin on a deep foam core wrinkles. Hoff and Mautner, 1945, whose `factor`
/// is 0.5.
pub(super) fn wrinkling_stress(factor: f64, skin: f64, foam: f64, foam_shear: f64) -> f64 {
    factor * (skin * foam * foam_shear).cbrt()
}

impl SizedSkin {
    /// Mass of each square metre.
    pub(super) fn areal_mass<T: Scalar>(&self, skin_thickness: T) -> T {
        let core = match self.support {
            SkinSupport::SandwichOnRibs { core, .. } => core.areal_mass(),
            SkinSupport::Foam { .. } | SkinSupport::RibsOnly => 0.0,
        };
        skin_thickness * self.laminate.density + core
    }

    /// Greatest strain in compression, or `None` for a skin that carries no bending.
    pub(super) fn greatest_strain<T: Scalar>(&self, chord: T) -> Option<T> {
        let Solid {
            modulus, strength, ..
        } = self.laminate;
        let stress = match self.support {
            SkinSupport::RibsOnly => return None,
            SkinSupport::Foam { wrinkling_stress } => T::from(wrinkling_stress),
            SkinSupport::SandwichOnRibs { core, spacing } => {
                // A flat plate between two ribs, simply supported all around. Timoshenko and
                // Gere, section 9.2, without the stiffness in twist, which is small for cloth
                // with its fibres along and across the span. A plate longer than it is wide
                // buckles in more than one half wave.
                let width = chord * self.coverage;
                let waves = if width.re() > spacing {
                    width.powi(-4) * spacing.powi(2) + spacing.powi(-2)
                } else {
                    width.powi(-2) * 2.0
                };
                waves * (PI.powi(2) * core.plate_stiffness(modulus))
            }
        };
        Some(smaller(stress, T::from(strength)) / modulus)
    }

    /// The skin on an airfoil whose camber and thickness are divided by chord.
    ///
    /// The line that a section bends around is taken to go through the middle of the spar, which is
    /// right where the caps are large. It lies at the angle at which the skin does not bend the
    /// wing forwards or backwards.
    pub(super) fn on<T: Scalar>(
        &self,
        airfoil: &Airfoil,
        [camber, thickness_ratio]: [T; 2],
        thickness: T,
    ) -> ShapedSkin<'_, T> {
        const STRIPS: u32 = 40;
        let width = self.coverage / f64::from(STRIPS);
        let places = || (0..STRIPS).map(|strip| (f64::from(strip) + 0.5) * width);
        let squares = places().map(|x| airfoil.half_thickness(x).powi(2));

        let spar = self.spar_place(airfoil);
        let rise = |x: f64| airfoil.camber_line(x) - airfoil.camber_line(spar);
        let slope = places().map(|x| rise(x) * (x - spar)).sum::<f64>()
            / places().map(|x| (x - spar).powi(2)).sum::<f64>();
        let reach = places().map(|x| {
            camber / thickness_ratio * (rise(x) - slope * (x - spar)) + airfoil.half_thickness(x)
        });
        ShapedSkin {
            skin: self,
            thickness,
            second_moment: thickness * (2.0 * width * squares.sum::<f64>()),
            reach: reach.fold(T::from(0.5), larger),
        }
    }

    /// Fraction of the chord. The spar is at the rear end of the skin, or where the airfoil is
    /// thickest under a skin that goes all around it.
    fn spar_place(&self, airfoil: &Airfoil) -> f64 {
        if self.coverage < 1.0 {
            self.coverage
        } else {
            airfoil.thickest()
        }
    }
}

/// Torque that turns a unit of length by one radian, for a chord of one. The skin and the web at
/// its rear edge are a closed tube, and the parts behind it add nothing. Bredt's formula.
pub(super) fn torsion_stiffness<T: Scalar>(
    spar: &Spar,
    skin: &SizedSkin,
    airfoil: &Airfoil,
    thickness_ratio: T,
    skin_thickness: T,
) -> T {
    const PIECES: u32 = 40;
    // Short pieces at the nose, where the airfoil bends most.
    let place = |piece: u32| skin.coverage * (f64::from(piece) / f64::from(PIECES)).powi(2);
    let (mut area, mut length) = (T::from(0.0), T::from(0.0));
    for piece in 0..PIECES {
        let (front, rear) = (place(piece), place(piece + 1));
        let heights = [front, rear].map(|x| thickness_ratio * airfoil.half_thickness(x));
        area += (heights[0] + heights[1]) * (rear - front);
        length += ((heights[1] - heights[0]).powi(2) + (rear - front).powi(2)).sqrt() * 2.0;
    }
    let web = thickness_ratio * 2.0 * airfoil.half_thickness(skin.coverage);
    let give = length / (skin_thickness * skin.shear_modulus)
        + web / (spar.minimum_web_thickness * spar.web_shear_modulus);
    area.powi(2) * 4.0 / give
}

/// Spar caps and a skin that bend as one beam. The web carries only shear, and the camber
/// of the airfoil adds no stiffness.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Section<T> {
    /// Distance between the caps.
    pub depth: T,
    /// Bending stiffness for each unit of cap area.
    per_cap_area: T,
    skin_stiffness: T,
    /// Bending stiffness for each unit of bending moment that strains the first part to
    /// its limit.
    least_per_moment: T,
}

impl<T: Scalar> Section<T> {
    pub fn new(spar: &Spar, skin: Option<&ShapedSkin<T>>, chord: T, thickness: T) -> Self {
        let depth = thickness * spar.depth_ratio;
        let caps = depth * 0.5 * (spar.caps.modulus / spar.caps.strength);
        let working = skin.and_then(|own| {
            let modulus = own.skin.laminate.modulus;
            let stiffness = chord * thickness.powi(2) * own.second_moment * modulus;
            let least = thickness * own.reach / own.skin.greatest_strain(chord)?;
            Some((stiffness, larger(caps, least)))
        });
        let (skin_stiffness, least_per_moment) = match working {
            Some(working) => working,
            None => (T::from(0.0), caps),
        };
        Self {
            depth,
            per_cap_area: depth.powi(2) * 0.5 * spar.caps.modulus,
            skin_stiffness,
            least_per_moment,
        }
    }

    /// Area of one cap with which the section just carries a bending moment.
    pub fn cap_area_for_moment(&self, moment: T) -> T {
        self.cap_area_for_stiffness(moment * self.least_per_moment)
    }

    /// Less than zero where the skin alone is stiff enough.
    pub fn cap_area_for_stiffness(&self, stiffness: T) -> T {
        (stiffness - self.skin_stiffness) / self.per_cap_area
    }

    pub fn stiffness(&self, cap_area: T) -> T {
        self.per_cap_area * cap_area + self.skin_stiffness
    }

    /// Bending moment that strains the first part to its limit.
    pub fn greatest_moment(&self, cap_area: T) -> T {
        self.stiffness(cap_area) / self.least_per_moment
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CARBON: Solid = Solid {
        density: 1500.0,
        modulus: 100e9,
        strength: 500e6,
    };

    fn spar() -> Spar {
        Spar {
            caps: CARBON,
            minimum_cap_area: 0.0,
            depth_ratio: 0.8,
            web_laminate: CARBON,
            web_shear_modulus: 21e9,
            web_core: None,
            minimum_web_thickness: 0.0002,
        }
    }

    fn skin(coverage: f64) -> SizedSkin {
        SizedSkin {
            name: "skin",
            laminate: Solid {
                modulus: 50e9,
                strength: 100e6,
                ..CARBON
            },
            shear_modulus: 4e9,
            support: SkinSupport::Foam {
                wrinkling_stress: 200e6,
            },
            coverage,
            stock_thickness: 0.0002,
        }
    }

    /// A chord of 0.25 m, 30 mm thick, under 0.2 mm of skin.
    fn section() -> Section<f64> {
        let skin = skin(1.0);
        let shaped = skin.on(&Airfoil::generic(), [0.0, 0.12], 0.0002);
        Section::new(&spar(), Some(&shaped), 0.25, 0.03)
    }

    /// The thickness formula squared is a polynomial in the root of x. Its integral over
    /// the chord is 0.137694, and 0.088019 over the first 45%.
    #[test]
    fn the_second_moment_matches_the_exact_integral() {
        for (coverage, integral) in [(1.0, 0.137694), (0.45, 0.088019)] {
            let skin = skin(coverage);
            let found = skin.on(&Airfoil::generic(), [0.0, 0.12], 1.0_f64);
            assert!((found.second_moment / (2.0 * integral) - 1.0).abs() < 1e-3);
            assert!((found.reach - 0.5).abs() < 1e-3);
        }
    }

    /// Up to 40% of the chord, a unit of camber rises by 5 x - 6.25 x^2. With a spar at 40%, where
    /// this is level, the skin in front of it lies at a slope of 0.75 * 6.25 * 0.4 = 1.875. At 30%
    /// of the chord, where the airfoil is thickest, the skin is 1.875 * 0.1 - 6.25 * 0.1^2 = 0.125
    /// above that line. A skin all around has its spar at 30%. Sums over 100,000 strips give it a
    /// reach of 0.6079 where the camber is as large as the thickness.
    #[test]
    fn camber_moves_the_skin_away_from_the_line_that_it_bends_around() {
        for (coverage, camber, expected) in [(0.4, 0.03, 0.5 + 0.25 * 0.125), (1.0, 0.12, 0.6079)] {
            let skin = skin(coverage);
            let found = skin.on(&Airfoil::generic(), [camber, 0.12], 0.0002_f64);
            assert!((found.reach - expected).abs() < 2.5e-3, "{}", found.reach);
        }
    }

    /// Caps of 5 mm2 that are 24 mm apart have 100 GPa * 5e-6 * 0.024^2 / 2 = 144 N m2. The
    /// skin has 50 GPa * 0.275387 * 0.25 * 0.03^2 * 0.0002 = 619.6 N m2.
    #[test]
    fn caps_and_skin_add_up() {
        let section = section();
        let stiffness: f64 = section.stiffness(5e-6);
        assert!((stiffness / 763.6 - 1.0).abs() < 1e-3, "{stiffness}");
        assert!((section.cap_area_for_stiffness(stiffness) - 5e-6).abs() < 1e-12);
    }

    /// The skin fails at a strain of 0.002, 15 mm from the middle, and the caps at 0.005,
    /// 12 mm from it. The skin limits the curvature to 0.1333 per metre.
    #[test]
    fn the_part_that_fails_first_sets_the_cap_area() {
        let section = section();
        let area: f64 = section.cap_area_for_moment(100.0);
        assert!((section.stiffness(area) * 0.002 / 0.015 - 100.0).abs() < 1e-9);
        assert!(section.cap_area_for_moment(80.0) < 0.0);
    }

    /// 0.5 * (50 GPa * 12 MPa * 5 MPa)^(1/3) = 0.5 * 144.22 MPa.
    #[test]
    fn soft_foam_lets_a_skin_wrinkle_before_it_is_crushed() {
        let wrinkling_stress = wrinkling_stress(0.5, 50e9, 12e6, 5e6);
        assert!((wrinkling_stress / 72.11e6 - 1.0).abs() < 1e-3);
        let skin = SizedSkin {
            support: SkinSupport::Foam { wrinkling_stress },
            ..skin(1.0)
        };
        let strain = skin.greatest_strain(0.25_f64).unwrap();
        assert!((strain - 1.4422e-3).abs() < 1e-6, "{strain}");
    }

    const BALSA: Core = Core {
        density: 140.0,
        thickness: 0.0015,
    };

    /// Faces 1.5 mm apart: D is 50 GPa * 0.0015^2 / 4 = 28125 N m for each metre of face
    /// thickness. Between ribs 75 mm apart, a 100 mm wide plate buckles at
    /// pi^2 * D * (1 / 0.075^2 + 0.075^2 / 0.1^4) = 64.96 MPa, and a 50 mm wide one at
    /// pi^2 * D * 2 / 0.05^2 = 222.1 MPa.
    #[test]
    fn a_sandwich_buckles_between_its_ribs() {
        let skin = SizedSkin {
            laminate: Solid {
                strength: 300e6,
                ..skin(0.5).laminate
            },
            support: SkinSupport::SandwichOnRibs {
                core: BALSA,
                spacing: 0.075,
            },
            ..skin(0.5)
        };
        for (chord, expected) in [(0.2, 64.96e6), (0.1, 222.1e6)] {
            let stress: f64 = skin.greatest_strain(chord).unwrap() * 50e9;
            assert!((stress / expected - 1.0).abs() < 1e-3, "{stress}");
        }
    }

    /// 5.35 * pi^2 * 28125 / 0.1^2 = 148.5 MPa.
    #[test]
    fn a_deep_web_buckles_in_shear() {
        let stress: f64 = BALSA.web_buckling_stress(50e9, 0.1);
        assert!((stress / 148.5e6 - 1.0).abs() < 1e-3, "{stress}");
    }

    /// Exact integrals along a chord of one and 12% of thickness give an area of 0.08221 and an
    /// outline of 2.0393 for the whole airfoil, and 0.04662 and 0.9336 with a web of 0.1116 for
    /// the first 45%.
    #[test]
    fn a_closed_tube_matches_the_formula_of_bredt() {
        for (coverage, expected) in [(1.0, 10603.0), (0.45, 7285.0)] {
            let found = torsion_stiffness(
                &spar(),
                &skin(coverage),
                &Airfoil::generic(),
                0.12_f64,
                0.0002,
            );
            assert!((found / expected - 1.0).abs() < 0.01, "{found}");
        }
    }

    #[test]
    fn a_skin_on_ribs_only_leaves_the_bending_to_the_caps() {
        let skin = SizedSkin {
            support: SkinSupport::RibsOnly,
            ..skin(1.0)
        };
        let shaped = skin.on(&Airfoil::generic(), [0.04, 0.12], 0.0002);
        let with = Section::new(&spar(), Some(&shaped), 0.25, 0.03);
        assert_eq!(with, Section::new(&spar(), None, 0.25, 0.03));
    }
}
