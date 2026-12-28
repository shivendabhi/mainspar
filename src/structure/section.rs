//! What carries the bending of a wing or tail at one distance from the root.

use crate::Scalar;
use crate::aero::half_thickness;
use crate::loads::larger;
use crate::material::{Layup, Solid};
use crate::structure::Spar;

/// Skin that carries bending together with the spar caps, from the leading edge backwards.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StressedSkin {
    pub name: &'static str,
    pub laminate: Solid,
    /// What the skin holds besides `laminate`, which adds mass and no stiffness.
    pub core: Layup,
    /// Share of the wetted area.
    pub coverage: f64,
    /// Thickness of all laminate together, where nothing else sets it.
    pub stock_thickness: f64,
}

impl StressedSkin {
    /// Second moment of area of both sides around the chord line, for a chord and an airfoil
    /// thickness of one.
    pub(super) fn second_moment<T: Scalar>(&self, skin_thickness: T) -> T {
        const STRIPS: u32 = 40;
        let width = self.coverage / f64::from(STRIPS);
        let square = |strip: u32| half_thickness((f64::from(strip) + 0.5) * width).powi(2);
        skin_thickness * (2.0 * width * (0..STRIPS).map(square).sum::<f64>())
    }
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
    /// `skin` is its laminate and its [`StressedSkin::second_moment`].
    pub fn new(spar: &Spar, skin: Option<(Solid, T)>, chord: T, thickness: T) -> Self {
        let depth = thickness * spar.depth_ratio;
        let caps = depth * 0.5 * (spar.caps.modulus / spar.caps.strength);
        let (skin_stiffness, least_per_moment) = match skin {
            Some((laminate, second_moment)) => (
                chord * thickness.powi(2) * second_moment * laminate.modulus,
                larger(
                    caps,
                    thickness * 0.5 * (laminate.modulus / laminate.strength),
                ),
            ),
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
            minimum_web_thickness: 0.0,
        }
    }

    fn skin(coverage: f64) -> StressedSkin {
        StressedSkin {
            name: "skin",
            laminate: Solid {
                modulus: 50e9,
                strength: 100e6,
                ..CARBON
            },
            core: Layup::default(),
            coverage,
            stock_thickness: 0.0002,
        }
    }

    /// A chord of 0.25 m, 30 mm thick, under 0.2 mm of skin.
    fn section() -> Section<f64> {
        let skin = skin(1.0);
        let second_moment = skin.second_moment(0.0002);
        Section::new(&spar(), Some((skin.laminate, second_moment)), 0.25, 0.03)
    }

    /// The thickness formula squared is a polynomial in the root of x. Its integral over
    /// the chord is 0.137694, and 0.088019 over the first 45%.
    #[test]
    fn the_second_moment_matches_the_exact_integral() {
        assert!((skin(1.0).second_moment(1.0_f64) / (2.0 * 0.137694) - 1.0).abs() < 1e-3);
        assert!((skin(0.45).second_moment(1.0_f64) / (2.0 * 0.088019) - 1.0).abs() < 1e-3);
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
}
