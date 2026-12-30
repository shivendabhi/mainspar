//! The shape of the aircraft that a set of unknowns stands for.

use crate::Scalar;
use crate::design::{
    Battery, Body, Boom, Design, LandingGear, Motor, Motors, Power, Propeller, Surface, Tail,
    TailShape, Taper, Wing,
};
use crate::loads::larger;
use crate::sizing::problem::Problem;
use crate::sizing::unknowns::Unknowns;

/// Space between the payload and the walls of the body.
pub(super) const CLEARANCE: f64 = 0.01;
/// Length of the body in front of the battery, for its nose and a motor.
pub(super) const NOSE_LENGTH: f64 = 0.08;
/// Width of the front end of the body divided by its full width. Like that of the rear end, it is
/// the middle of the weighed bodies in `data/aircraft/`.
const FRONT_END: f64 = 0.44;
const REAR_END: f64 = 0.47;
/// Greatest diameter of the boom, divided by the smaller side of the body around it. The walls of
/// the body take the rest.
pub(super) const BOOM_SHARE: f64 = 0.7;
/// Length that the avionics take, behind the payload.
pub(crate) const AVIONICS_LENGTH: f64 = 0.12;

/// Span of the horizontal tail divided by its chord.
const TAIL_ASPECT_RATIO: f64 = 4.0;
/// Height of the fin divided by its chord.
const FIN_ASPECT_RATIO: f64 = 1.5;
const TAIL_THICKNESS: f64 = 0.10;
/// Angle by which the wing tips point down, in radians. It keeps the tips flying
/// when the root stalls.
const WASHOUT: f64 = 0.035;
/// Length of the boom inside the body.
pub(super) const BOOM_OVERLAP: f64 = 0.15;
/// Rear diameter of the boom divided by its front diameter.
const BOOM_TAPER: f64 = 0.6;

/// Space between the propeller and the ground, with the body level.
const PROPELLER_CLEARANCE: f64 = 0.03;
/// Least space between the body and the ground.
const BODY_CLEARANCE: f64 = 0.08;

impl Problem<'_> {
    pub(super) fn design<T: Scalar>(&self, unknowns: &Unknowns<T>) -> Design<T> {
        let &Unknowns {
            wing_x, tail_arm, ..
        } = unknowns;
        let wing = Surface {
            span: unknowns.wing_span,
            root_chord: unknowns.wing_chord,
            tip_chord: unknowns.wing_chord * unknowns.wing_taper,
            thickness_ratio: unknowns.wing_thickness,
        };
        let fin_area = wing.area() * wing.span * self.brief.rules.fin_volume / tail_arm;
        let [width, height] = self.section;
        // The body is wide enough at its rear end to hold the boom.
        let boom_end = unknowns.boom_diameter / (width.min(height) * BOOM_SHARE);
        let [width, height] = [width, height].map(T::from);
        Design {
            wing: Wing {
                surface: wing,
                airfoil: self.brief.airfoil.clone(),
                x: wing_x,
                camber: unknowns.wing_camber,
                washout: T::from(WASHOUT),
                skin: unknowns.wing_skin,
            },
            tail: self.tail(unknowns.tail_span, fin_area, tail_arm),
            body: Body {
                length: unknowns.body_length,
                width,
                height,
                nose: Taper {
                    length: T::from(NOSE_LENGTH),
                    end: T::from(FRONT_END),
                },
                cone: Taper {
                    length: T::from(self.cone_length()),
                    end: larger(T::from(REAR_END), boom_end),
                },
                boom: Some(Boom {
                    count: 1,
                    length: wing_x + tail_arm - unknowns.body_length + BOOM_OVERLAP,
                    front_diameter: unknowns.boom_diameter,
                    rear_diameter: unknowns.boom_diameter * BOOM_TAPER,
                }),
            },
            landing_gear: (self.brief.style.landing_gear)
                .then(|| self.landing_gear(unknowns.propeller_diameter)),
            power: Power {
                motor: Motor {
                    mass: unknowns.motor_mass,
                    torque_constant: unknowns.torque_constant,
                },
                propeller: Propeller {
                    diameter: unknowns.propeller_diameter,
                    pitch: unknowns.propeller_diameter * unknowns.propeller_pitch,
                },
                battery: Battery {
                    mass: unknowns.battery_mass,
                    voltage: T::from(self.brief.battery_voltage),
                },
            },
        }
    }

    /// The cone starts behind the payload and holds the avionics.
    fn cone_length(&self) -> f64 {
        let [width, height] = self.section;
        (width.max(height) * self.brief.rules.tail_cone).max(AVIONICS_LENGTH)
    }

    fn landing_gear<T: Scalar>(&self, propeller_diameter: T) -> LandingGear<T> {
        let body_height = self.section[1];
        // Above the bottom of the body. The wing sits on top of the body.
        let shaft_height = match self.concept.motors {
            Motors::One => body_height * 0.5,
            Motors::Two => body_height,
        };
        let height = propeller_diameter * 0.5 + (PROPELLER_CLEARANCE - shaft_height);
        LandingGear {
            height: larger(height, T::from(BODY_CLEARANCE)),
        }
    }

    /// A tail that does the work of a level tail with span `level_span` and of a fin with
    /// area `fin_area`.
    fn tail<T: Scalar>(&self, level_span: T, fin_area: T, arm: T) -> Tail<T> {
        let straight = |span: T, chord: T| Surface {
            span,
            root_chord: chord,
            tip_chord: chord,
            thickness_ratio: T::from(TAIL_THICKNESS),
        };
        match self.concept.tail {
            TailShape::Conventional => {
                let fin_height = (fin_area * FIN_ASPECT_RATIO).sqrt();
                Tail {
                    surface: straight(level_span, level_span / TAIL_ASPECT_RATIO),
                    dihedral: T::from(0.0),
                    fin: Some(straight(fin_height, fin_height / FIN_ASPECT_RATIO)),
                    arm,
                    // The wing sits on the body, and the tail on a boom at mid height.
                    height: T::from(self.section[1] * -0.5),
                }
            }
            // The panels have the area of the level tail and the fin together. Their
            // dihedral splits it between the two.
            TailShape::Vee => {
                let level_area = level_span * level_span / TAIL_ASPECT_RATIO;
                let area = (level_area + fin_area) * self.models.aerodynamics.vee_tail_area();
                let span = (area * TAIL_ASPECT_RATIO).sqrt();
                Tail {
                    surface: straight(span, span / TAIL_ASPECT_RATIO),
                    dihedral: (fin_area / level_area).sqrt().atan(),
                    fin: None,
                    arm,
                    // The boom leaves the top of the body, so that the panels stay above
                    // the wake of the wing. Panels that cross a wake line get a false
                    // thrust.
                    height: T::from(0.0),
                }
            }
        }
    }
}
