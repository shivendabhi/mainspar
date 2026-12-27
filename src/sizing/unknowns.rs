//! The numbers that sizing finds.

use crate::Scalar;
use crate::design::Lift;

/// Defines [`Unknowns`] and its order in one list.
macro_rules! unknowns {
    ($($(#[$doc:meta])* $field:ident,)*) => {
        /// One value for each unknown. The optimizer sees them as an array.
        #[derive(Debug, Clone, Copy, PartialEq)]
        pub(crate) struct Unknowns<T> {
            $($(#[$doc])* pub $field: T,)*
        }

        pub(crate) const COUNT: usize = [$(stringify!($field)),*].len();

        impl<T> Unknowns<T> {
            pub fn from_array([$($field),*]: [T; COUNT]) -> Self {
                Self { $($field),* }
            }

            pub fn into_array(self) -> [T; COUNT] {
                [$(self.$field),*]
            }
        }
    };
}

unknowns! {
    airspeed,
    /// Angle of attack of the wing root in cruise.
    angle,
    tail_angle,
    cruise_shaft_speed,
    climb_shaft_speed,
    wing_span,
    wing_chord,
    /// Tip chord divided by root chord.
    wing_taper,
    wing_thickness,
    wing_camber,
    /// Distance of the wing behind the nose.
    wing_x,
    tail_arm,
    /// Span of the level tail that the tail stands for.
    tail_span,
    body_length,
    boom_diameter,
    motor_mass,
    torque_constant,
    propeller_diameter,
    /// Pitch divided by diameter.
    propeller_pitch,
    battery_mass,
}

/// The range of one unknown, and how the optimizer sees it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Variable {
    pub name: &'static str,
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
    const fn ratio(name: &'static str, range: (f64, f64), usual: (f64, f64)) -> Self {
        Self {
            name,
            range,
            usual,
            scale: Scale::Ratio,
        }
    }

    /// For unknowns that can be zero, or that vary little.
    const fn linear(name: &'static str, range: (f64, f64), usual: (f64, f64), unit: f64) -> Self {
        Self {
            name,
            range,
            usual,
            scale: Scale::Linear(unit),
        }
    }

    pub fn scaled(&self, value: f64) -> f64 {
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
    pub fn of(lift: Lift) -> Self {
        // Bora does not know thinner airfoils at their greatest lift.
        let thinnest = match lift {
            Lift::Plain => 0.09,
            Lift::Flapped => 0.12,
        };
        let (ratio, linear) = (Variable::ratio, Variable::linear);
        Self {
            airspeed: ratio("airspeed", (10.0, 80.0), (30.0, 45.0)),
            angle: linear("angle of attack", (-0.10, 0.20), (0.0, 0.06), 0.2),
            tail_angle: linear("tail angle", (-0.20, 0.20), (-0.04, 0.02), 0.2),
            cruise_shaft_speed: ratio("shaft speed in cruise", (100.0, 3000.0), (500.0, 1000.0)),
            climb_shaft_speed: ratio("shaft speed in the climb", (100.0, 3000.0), (600.0, 1200.0)),
            wing_span: ratio("wing span", (0.8, 12.0), (2.0, 4.5)),
            wing_chord: ratio("wing chord", (0.08, 1.5), (0.20, 0.45)),
            wing_taper: ratio("wing taper", (0.4, 1.0), (0.45, 0.95)),
            wing_thickness: ratio("wing thickness", (thinnest, 0.18), (thinnest + 0.01, 0.16)),
            // The model of the greatest lift covers 2% camber and more.
            wing_camber: linear("wing camber", (0.02, 0.05), (0.025, 0.045), 0.05),
            wing_x: ratio("wing position", (0.15, 4.0), (0.45, 0.8)),
            tail_arm: ratio("tail arm", (0.3, 6.0), (0.8, 1.5)),
            tail_span: ratio("tail span", (0.15, 4.0), (0.5, 1.0)),
            body_length: ratio("body length", (0.3, 5.0), (0.8, 1.3)),
            boom_diameter: ratio("boom diameter", (0.01, 0.15), (0.02, 0.05)),
            motor_mass: ratio("motor mass", (0.03, 2.0), (0.15, 0.5)),
            torque_constant: ratio("motor torque constant", (0.003, 0.3), (0.015, 0.04)),
            propeller_diameter: ratio("propeller diameter", (0.15, 1.0), (0.3, 0.5)),
            propeller_pitch: ratio("propeller pitch", (0.4, 1.4), (0.6, 1.1)),
            battery_mass: ratio("battery mass", (0.2, 60.0), (2.0, 7.0)),
        }
    }
}
