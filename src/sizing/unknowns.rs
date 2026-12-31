//! The numbers that sizing finds.

use std::ops::{Index, IndexMut};

use serde::{Deserialize, Serialize};

use crate::Scalar;
use crate::design::Lift;
use crate::sizing::Brief;
use crate::sizing::geometry::CLEARANCE;

/// Defines [`Unknowns`] and its order in one list.
macro_rules! unknowns {
    ($($(#[$doc:meta])* $field:ident,)*) => {
        /// One value for each number that sizing finds. Every other dimension follows from
        /// these, the brief, and the concept.
        #[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
        #[serde(default, deny_unknown_fields)]
        pub struct Unknowns<T> {
            $($(#[$doc])* pub $field: T,)*
        }

        /// The names of the fields of [`Unknowns`], in order.
        pub const NAMES: [&str; COUNT] = [$(stringify!($field)),*];
        pub(crate) const COUNT: usize = [$(stringify!($field)),*].len();

        impl<T> Unknowns<T> {
            pub(crate) fn from_array([$($field),*]: [T; COUNT]) -> Self {
                Self { $($field),* }
            }

            /// The value of the field that has this name.
            pub fn get(&self, name: &str) -> Option<&T> {
                match name {
                    $(stringify!($field) => Some(&self.$field),)*
                    _ => None,
                }
            }

            pub fn get_mut(&mut self, name: &str) -> Option<&mut T> {
                match name {
                    $(stringify!($field) => Some(&mut self.$field),)*
                    _ => None,
                }
            }

            pub(crate) fn map<U>(self, change: impl Fn(T) -> U) -> Unknowns<U> {
                Unknowns { $($field: change(self.$field)),* }
            }

            pub(crate) fn into_array(self) -> [T; COUNT] {
                [$(self.$field),*]
            }
        }
    };
}

unknowns! {
    /// In cruise.
    airspeed,
    /// Angle of attack of the wing root in cruise.
    angle,
    /// Angle of the tail to the wing root in cruise.
    tail_angle,
    /// Shaft speeds are in radians per second.
    cruise_shaft_speed,
    climb_shaft_speed,
    wing_span,
    /// At the root.
    wing_chord,
    /// Tip chord divided by root chord.
    wing_taper,
    /// Airfoil thickness divided by chord.
    wing_thickness,
    /// Height of the airfoil's camber line, divided by chord.
    wing_camber,
    /// Thickness of the wing skin, all layers together.
    wing_skin,
    /// Distance of the wing quarter chord behind the nose.
    wing_x,
    /// Distance from the wing quarter chord to the tail quarter chord.
    tail_arm,
    /// Span of the level tail that the tail stands for.
    tail_span,
    body_length,
    /// At its front end.
    boom_diameter,
    /// Of one motor.
    motor_mass,
    /// Torque of one motor for each ampere, in newton metres.
    torque_constant,
    propeller_diameter,
    /// Pitch divided by diameter.
    propeller_pitch,
    battery_mass,
    /// Least space between the payload and the outside of the body, on each side.
    payload_clearance,
    /// The mission gives this and the distance, unless a score leaves them open.
    payload_mass,
    distance,
}

/// `unknowns["wing_span"]` is `unknowns.wing_span`. It panics on a name that is not a field.
impl<T> Index<&str> for Unknowns<T> {
    type Output = T;

    fn index(&self, name: &str) -> &T {
        self.get(name)
            .unwrap_or_else(|| panic!("no unknown is named `{name}`"))
    }
}

impl<T> IndexMut<&str> for Unknowns<T> {
    fn index_mut(&mut self, name: &str) -> &mut T {
        self.get_mut(name)
            .unwrap_or_else(|| panic!("no unknown is named `{name}`"))
    }
}

/// The range of one unknown, and how the optimizer sees it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Variable {
    /// Lowest and highest value that the models cover.
    pub range: (f64, f64),
    /// Range of the starting points.
    pub usual: (f64, f64),
    scale: Scale,
}

#[derive(Debug, Clone, Copy)]
enum Scale {
    /// The optimizer sees the logarithm.
    Ratio,
    /// The optimizer sees the value divided by this.
    Linear(f64),
}

impl Variable {
    const fn ratio(range: (f64, f64), usual: (f64, f64)) -> Self {
        Self {
            range,
            usual,
            scale: Scale::Ratio,
        }
    }

    /// For unknowns that can be zero, or that vary little.
    const fn linear(range: (f64, f64), usual: (f64, f64), unit: f64) -> Self {
        Self {
            range,
            usual,
            scale: Scale::Linear(unit),
        }
    }

    pub fn scaled<T: Scalar>(&self, value: T) -> T {
        match self.scale {
            Scale::Ratio => value.ln(),
            Scale::Linear(unit) => value / unit,
        }
    }

    pub fn unscaled<T: Scalar>(&self, scaled: T) -> T {
        match self.scale {
            Scale::Ratio => scaled.exp(),
            Scale::Linear(unit) => scaled * unit,
        }
    }

    /// `range`, as the optimizer sees it.
    pub fn bounds(&self) -> (f64, f64) {
        (self.scaled(self.range.0), self.scaled(self.range.1))
    }
}

impl Unknowns<Variable> {
    pub(crate) fn of(brief: &Brief, lift: Lift) -> Self {
        let (payload_mass, distance) = brief.open();
        let mission = &brief.mission;
        let payload_mass = payload_mass.unwrap_or((mission.payload.mass, mission.payload.mass));
        let distance = distance.unwrap_or((mission.distance, mission.distance));
        // Bora does not know thinner airfoils at their greatest lift. With flaps, it knows some
        // that the brief may give, but no thin NACA airfoils.
        let thinnest = match (lift, brief.airfoil.proportions()) {
            (Lift::Flapped, None) => 0.12,
            _ => 0.09,
        };
        let skin = brief.style.wing.skin_range();
        let (ratio, linear) = (Variable::ratio, Variable::linear);
        Self {
            airspeed: ratio((10.0, 80.0), (30.0, 45.0)),
            angle: linear((-0.10, 0.20), (0.0, 0.06), 0.2),
            tail_angle: linear((-0.20, 0.20), (-0.04, 0.02), 0.2),
            cruise_shaft_speed: ratio((100.0, 3000.0), (500.0, 1000.0)),
            climb_shaft_speed: ratio((100.0, 3000.0), (600.0, 1200.0)),
            wing_span: ratio((0.8, 12.0), (2.0, 4.5)),
            wing_chord: ratio((0.08, 1.5), (0.20, 0.45)),
            wing_taper: ratio((0.4, 1.0), (0.45, 0.95)),
            wing_thickness: ratio((thinnest, 0.18), (thinnest + 0.01, 0.16)),
            // The model of the greatest lift covers 2% camber and more.
            wing_camber: linear((0.02, 0.05), (0.025, 0.045), 0.05),
            wing_skin: ratio(skin, (skin.0, 3.0 * skin.0)),
            wing_x: ratio((0.15, 4.0), (0.45, 0.8)),
            tail_arm: ratio((0.3, 6.0), (0.8, 1.5)),
            tail_span: ratio((0.15, 4.0), (0.5, 1.0)),
            body_length: ratio((0.3, 5.0), (0.8, 1.3)),
            boom_diameter: ratio((0.01, 0.15), (0.02, 0.05)),
            motor_mass: ratio((0.03, 2.0), (0.15, 0.5)),
            torque_constant: ratio((0.003, 0.3), (0.015, 0.04)),
            propeller_diameter: ratio((0.15, 1.0), (0.3, 0.5)),
            propeller_pitch: ratio((0.4, 1.4), (0.6, 1.1)),
            battery_mass: ratio((0.2, 60.0), (2.0, 7.0)),
            payload_clearance: ratio((CLEARANCE, 0.1), (CLEARANCE, CLEARANCE)),
            payload_mass: linear(payload_mass, payload_mass, 1.0),
            distance: ratio(distance, distance),
        }
    }
}
