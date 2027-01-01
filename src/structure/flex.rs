//! How far a wing bends and twists in flight, and how fast it can fly before it twists off.

use serde::Serialize;

use crate::Scalar;
use crate::design::Wing;
use crate::loads::{GRAVITY, LoadRequirements, WingRatios};
use crate::structure::beam::{HalfSpan, STRIPS};
use crate::structure::section::torsion_stiffness;
use crate::structure::surface::SizedSpar;
use crate::structure::{SparSection, SurfaceConstruction, wing_loads, wing_skin};

/// Distance from the quarter chord back to the line that the wing twists around, divided by
/// chord. An assumption.
const LIFT_ARM: f64 = 0.15;

/// How a wing bends and twists.
///
/// The aerodynamics work with the shape that the wing has in cruise. A wing that is built with
/// `build_washout`, and with its tips lower by `tip_rise`, has that shape in cruise.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct WingFlex<T> {
    /// From the root to the tip.
    pub spar: Vec<SparSection<T>>,
    /// Lift of the whole wing, in newtons, that it must carry without breaking.
    pub ultimate_lift: T,
    /// What better numbers make of the formulas.
    pub ratios: WingRatios<T>,
    /// Torque that turns a unit of length by one radian, at the root. It changes with the cube
    /// of the chord.
    pub torsion_stiffness: T,
    /// How far the tips rise in cruise.
    pub tip_rise: T,
    /// How far the tips turn in cruise, nose up.
    pub tip_twist: T,
    /// How far the tips turn in level flight at the highest airspeed, nose up.
    pub fastest_tip_twist: T,
    /// Airspeed at which the wing twists off.
    pub twist_off_airspeed: T,
    /// Angle by which the tips point down from the root as the wing is built.
    pub build_washout: T,
}

impl<T: Scalar> WingFlex<T> {
    /// `None` for a wing without a spar or without a skin whose thickness is a dimension.
    pub fn new(
        wing: &Wing<T>,
        construction: &SurfaceConstruction,
        requirements: &LoadRequirements<T>,
        takeoff_mass: T,
        cruise_airspeed: T,
    ) -> Option<Self> {
        let (spar, skin) = (
            construction.spar.as_ref()?,
            construction.sized_skin.as_ref()?,
        );
        let loads = wing_loads(&wing.surface, requirements, takeoff_mass);
        let shaped = wing_skin(wing, construction);
        let sized = SizedSpar::new(spar, shaped, &wing.surface, loads);
        let tube = Tube {
            wing,
            root_stiffness: wing.surface.root_chord.powi(3)
                * torsion_stiffness(
                    spar,
                    skin,
                    &wing.airfoil,
                    wing.surface.thickness_ratio,
                    wing.skin,
                )
                * requirements.wing.twist,
        };
        let weight = takeoff_mass * GRAVITY;
        let pressure = |airspeed: T| airspeed.powi(2) * (0.5 * requirements.air_density);
        let cruise = tube.level_flight(pressure(cruise_airspeed), weight);
        let tip_twist = cruise[STRIPS - 1];
        let twist_off = tube.twist_off_pressure(wing.surface.lift_slope());
        Some(Self {
            spar: sized.sections(),
            ultimate_lift: loads.limit * loads.safety_factor,
            ratios: requirements.wing,
            torsion_stiffness: tube.root_stiffness,
            tip_rise: sized.tip_deflection() * weight / loads.limit,
            tip_twist,
            fastest_tip_twist: tube.faster_tip_angle(
                &cruise,
                pressure(requirements.airspeed),
                weight,
            ),
            twist_off_airspeed: (twist_off / (0.5 * requirements.air_density)).sqrt(),
            build_washout: wing.washout + tip_twist,
        })
    }
}

/// A wing that twists as a closed tube, with its root held still.
struct Tube<'a, T> {
    wing: &'a Wing<T>,
    root_stiffness: T,
}

impl<T: Scalar> Tube<'_, T> {
    /// Angle of each strip in level flight, nose up, from the loads on the shape that the wing
    /// has in cruise. `lift` is that of the whole wing.
    fn level_flight(&self, pressure: T, lift: T) -> Vec<T> {
        let half = HalfSpan::new(&self.wing.surface, lift);
        let camber_moment =
            pressure * self.wing.camber * self.wing.airfoil.moment_per_camber * self.strip_width();
        let torques: Vec<T> = (0..STRIPS)
            .map(|strip| {
                let chord = self.chord(strip);
                let lift = half.stations[strip].shear - half.stations[strip + 1].shear;
                camber_moment * chord.powi(2) + lift * chord * LIFT_ARM
            })
            .collect();
        self.angles(&torques)
    }

    /// Angle of the tip, nose up, at a higher dynamic pressure than in cruise. The wing then has
    /// another shape than in cruise, which moves some of its lift.
    fn faster_tip_angle(&self, cruise: &[T], pressure: T, lift: T) -> T {
        /// Each one adds less than half as much as the one before it, for a wing that is far
        /// enough from its twist-off speed.
        const ROUNDS: usize = 5;
        let without: Vec<T> = self.level_flight(pressure, lift);
        let slope = pressure * self.wing.surface.lift_slope();
        let mut angles = without.clone();
        for _ in 0..ROUNDS {
            let turned: Vec<T> = angles.iter().zip(cruise).map(|(a, b)| *a - *b).collect();
            // The pilot holds the lift, so the root turns against the mean of the twist.
            let (mut area, mut moved) = (T::from(0.0), T::from(0.0));
            for (strip, turned) in turned.iter().enumerate() {
                area += self.chord(strip);
                moved += self.chord(strip) * *turned;
            }
            let mean = moved / area;
            let torques = self.torques_of_twist(&turned, slope, mean);
            let added = self.angles(&torques);
            angles = without.iter().zip(added).map(|(a, b)| *a + b).collect();
        }
        angles[STRIPS - 1]
    }

    /// Torque on each strip from the lift that comes with its angle above `level`. `slope` is
    /// the lift of a unit of area for each radian.
    fn torques_of_twist(&self, angles: &[T], slope: T, level: T) -> Vec<T> {
        let arm = slope * self.strip_width() * LIFT_ARM;
        let angles = angles.iter().enumerate();
        angles
            .map(|(strip, angle)| (*angle - level) * arm * self.chord(strip).powi(2))
            .collect()
    }

    /// Dynamic pressure at which the lift that comes with a twist is enough to hold the twist.
    /// `lift_slope` is that of the wing.
    fn twist_off_pressure(&self, lift_slope: T) -> T {
        /// For the shape of the twist. The other shapes shrink by a factor of four or more in
        /// each round.
        const ROUNDS: usize = 3;
        let mut angles = vec![T::from(1.0); STRIPS];
        let mut pressure = T::from(0.0);
        for _ in 0..ROUNDS {
            // At a dynamic pressure of one.
            let torques = self.torques_of_twist(&angles, lift_slope, T::from(0.0));
            let work = |angles: &[T]| -> T {
                let pairs = angles.iter().zip(&torques);
                pairs.map(|(angle, torque)| *angle * *torque).sum()
            };
            let next = self.angles(&torques);
            pressure = work(&angles) / work(&next);
            angles = next.into_iter().map(|angle| angle * pressure).collect();
        }
        pressure
    }

    fn strip_width(&self) -> T {
        self.wing.surface.span * (0.5 / STRIPS as f64)
    }

    /// In the middle of a strip.
    fn chord(&self, strip: usize) -> T {
        self.wing
            .surface
            .chord_at((strip as f64 + 0.5) / STRIPS as f64)
    }

    /// Angle in the middle of each strip, from the torque on each.
    fn angles(&self, torques: &[T]) -> Vec<T> {
        let mut torque: T = torques.iter().copied().sum();
        let mut angle = T::from(0.0);
        torques
            .iter()
            .enumerate()
            .map(|(strip, own)| {
                let taper = self.chord(strip) / self.wing.surface.root_chord;
                let half_strip = self.strip_width() * 0.5 / (self.root_stiffness * taper.powi(3));
                // The torque falls along the strip.
                let middle = angle + (torque - *own * 0.25) * half_strip;
                angle = middle + (torque - *own * 0.75) * half_strip;
                torque -= *own;
                middle
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::aero::Airfoil;
    use crate::design::Surface;
    use crate::material::Properties;
    use crate::structure::{BodyStyle, Style, SurfaceLoads, TailStyle, WingStyle};

    fn straight() -> Wing<f64> {
        Wing {
            surface: Surface {
                span: 2.0,
                root_chord: 0.2,
                tip_chord: 0.2,
                thickness_ratio: 0.12,
            },
            airfoil: Airfoil::generic(),
            x: 0.5,
            camber: 0.04,
            washout: 0.0,
            skin: 0.0002,
        }
    }

    const STYLE: Style = Style {
        wing: WingStyle::Shell,
        tail: TailStyle::Shell,
        body: BodyStyle::Shell,
        landing_gear: false,
    };

    /// The twist-off pressure of a straight wing is (pi / 2)^2 GJ / (a e c^2 L^2), with the arm
    /// e as a share of the chord. Bisplinghoff, Ashley, and Halfman, Aeroelasticity, chapter 8.
    #[test]
    fn a_straight_wing_twists_off_at_the_published_speed() {
        let tube = Tube {
            wing: &straight(),
            root_stiffness: 30.0,
        };
        let expected = (PI / 2.0).powi(2) * 30.0 / (5.0 * LIFT_ARM * 0.2 * 0.2);
        let found = tube.twist_off_pressure(5.0);
        assert!((found / expected - 1.0).abs() < 0.002, "{found} {expected}");
    }

    /// A steady torque m on each metre turns the tip by m L^2 / (2 GJ). Without lift, m is
    /// 200 Pa * 0.2^2 * 0.04 * -2.656 = -0.850 N, which gives -0.01416 rad.
    #[test]
    fn camber_turns_the_nose_down() {
        let tube = Tube {
            wing: &straight(),
            root_stiffness: 30.0,
        };
        let angle = tube.level_flight(200.0, 0.0)[STRIPS - 1];
        assert!((angle + 0.01416).abs() < 1e-4, "{angle}");
    }

    /// The lift acts in front of the line that the wing twists around.
    #[test]
    fn lift_turns_the_nose_up() {
        let tube = Tube {
            wing: &straight(),
            root_stiffness: 30.0,
        };
        assert!(tube.level_flight(0.0, 50.0)[STRIPS - 1] > 0.0);
    }

    #[test]
    fn camber_asks_for_a_stronger_spar() {
        let construction = STYLE.construction(&Properties::standard()).unwrap().wing;
        let loads = SurfaceLoads {
            limit: 400.0,
            safety_factor: 1.5,
            max_tip_deflection: None,
            bending_stiffness: 1.0,
            strength: 1.0,
        };
        let root_cap = |camber| {
            let wing = Wing {
                camber,
                ..straight()
            };
            let (spar, skin) = (
                construction.spar.as_ref().unwrap(),
                wing_skin(&wing, &construction),
            );
            SizedSpar::new(spar, skin, &wing.surface, loads).sections()[0].cap_area
        };
        assert!(root_cap(0.04) > 1.02 * root_cap(0.0));
    }

    /// The spar is sized at a load of 3.8 times the weight, so the tips rise 3.8 times as far
    /// there as in cruise.
    #[test]
    fn the_wing_is_built_without_the_bend_and_twist_of_cruise() {
        let wing = Wing {
            washout: 0.03,
            ..straight()
        };
        let properties = Properties::standard();
        let construction = STYLE.construction(&properties).unwrap().wing;
        let requirements = LoadRequirements {
            manoeuvre_factor: 3.8,
            airspeed: 30.0,
            air_density: 1.2,
            gust_speed: 0.0,
            safety_factor: 1.5,
            landing_factor: 4.0,
            wing_max_lift: 1.5,
            tail_max_lift: 0.8,
            max_tip_deflection: None,
            wing: WingRatios::calculated(),
        };
        let flex = WingFlex::new(&wing, &construction, &requirements, 3.0, 24.0).unwrap();
        assert!(flex.tip_twist < 0.0);
        assert_eq!(flex.build_washout, 0.03 + flex.tip_twist);
        let loads = wing_loads(&wing.surface, &requirements, 3.0);
        let spar = construction.spar.as_ref().unwrap();
        let shaped = wing_skin(&wing, &construction);
        let sized = SizedSpar::new(spar, shaped, &wing.surface, loads);
        assert!((sized.tip_deflection() / flex.tip_rise - 3.8).abs() < 1e-9);
    }

    /// The wing twists further than in cruise, which takes lift from its tips and twists it more.
    /// Only the loads would turn the tips by (30 / 24)^2 as much, without lift.
    #[test]
    fn twist_feeds_itself_at_high_speed() {
        let tube = Tube {
            wing: &straight(),
            root_stiffness: 30.0,
        };
        let cruise = tube.level_flight(345.6, 0.0);
        let fastest = tube.faster_tip_angle(&cruise, 540.0, 0.0);
        let ratio = fastest / cruise[STRIPS - 1];
        assert!(ratio > 1.5625 && ratio < 1.7, "{ratio}");
    }
}
