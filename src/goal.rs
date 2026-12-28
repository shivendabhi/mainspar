//! What makes one aircraft better than another.

use std::fmt;
use std::sync::Arc;

use serde::Serialize;

use crate::Scalar;
use crate::material::Estimate;

/// What to look for among the aircraft that meet every requirement.
#[derive(Debug, Clone, Default)]
pub enum Goal {
    /// The least takeoff mass.
    #[default]
    Lightest,
    Highest(Score),
}

/// Lowest and highest value.
pub type Range = (f64, f64);

/// A formula of yours over what an aircraft does, such as contest points or the area that it
/// maps in a flight. More is better.
///
/// The formula must be above zero and change smoothly. A search cannot follow a score that
/// moves in steps, such as whole laps.
///
/// The mission normally gives the payload mass and the distance. Open one of them, and
/// sizing finds the value with the highest score. A score that always grows with the size of
/// the aircraft also needs a limit, such as
/// [`max_takeoff_mass`](crate::mission::Mission::max_takeoff_mass).
#[derive(Clone)]
pub struct Score {
    formula: Arc<dyn Fn(&Flown) -> f64 + Send + Sync>,
    /// Lowest and highest payload mass to try, in place of the one in the mission. The size
    /// of the payload stays the same.
    pub payload_mass: Option<Range>,
    /// Lowest and highest distance to try, in place of the one in the mission.
    pub distance: Option<Range>,
}

impl Score {
    pub fn new(formula: impl Fn(&Flown) -> f64 + Send + Sync + 'static) -> Self {
        Self {
            formula: Arc::new(formula),
            payload_mass: None,
            distance: None,
        }
    }
}

impl fmt::Debug for Score {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Score")
            .field("payload_mass", &self.payload_mass)
            .field("distance", &self.distance)
            .finish_non_exhaustive()
    }
}

/// Defines [`Flown`] and its order in one list.
macro_rules! flown {
    ($($(#[$doc:meta])* $field:ident,)*) => {
        /// What an aircraft does on its mission, and what it takes to do it.
        #[derive(Debug, Clone, Copy, PartialEq, Serialize)]
        pub struct Flown<T = f64> {
            $($(#[$doc])* pub $field: T,)*
        }

        impl<T: Scalar> Flown<T> {
            fn values(&self) -> Flown {
                Flown { $($field: self.$field.re()),* }
            }

            /// `formula` at these numbers. Its slope with respect to each of them comes
            /// from a small step to either side, because the formula takes plain numbers.
            fn follow(&self, formula: impl Fn(&Flown) -> f64) -> T {
                const STEP: f64 = 1e-6;
                let here = self.values();
                let mut result = T::from(formula(&here));
                $({
                    let step = STEP * if here.$field == 0.0 { 1.0 } else { here.$field };
                    let at = |$field| formula(&Flown { $field, ..here });
                    let slope = (at(here.$field + step) - at(here.$field - step)) / (2.0 * step);
                    result += (self.$field - here.$field) * slope;
                })*
                result
            }
        }
    };
}

flown! {
    takeoff_mass,
    payload_mass,
    /// Over the ground.
    distance,
    /// For the whole distance, in seconds.
    flight_time,
    /// In cruise.
    airspeed,
    /// Energy that the flight takes out of the battery, in joules.
    energy_used,
    /// Energy of the full battery, in joules.
    stored_energy,
    wing_span,
    wing_area,
}

impl Goal {
    /// What the goal rates an aircraft by: its takeoff mass, or its score.
    pub fn merit(&self, flown: &Flown) -> f64 {
        match self {
            Self::Lightest => flown.takeoff_mass,
            Self::Highest(score) => (score.formula)(flown),
        }
    }

    /// The burden is what sizing makes as small as it can. It is the takeoff mass, or one
    /// over the score. This is its logarithm.
    pub(crate) fn log_burden<T: Scalar>(&self, flown: &Flown<T>) -> T {
        match self {
            Self::Lightest => flown.takeoff_mass.ln(),
            Self::Highest(score) => -flown.follow(|flown| (score.formula)(flown).ln()),
        }
    }

    /// Turns a merit into a burden, and a burden into a merit.
    pub(crate) fn convert(&self, value: f64) -> f64 {
        match self {
            Self::Lightest => value,
            Self::Highest(_) => 1.0 / value,
        }
    }

    /// Turns a burden and its range into the merit and its range.
    pub(crate) fn merit_of(&self, burden: Estimate) -> Estimate {
        let [value, low, high] =
            [burden.value, burden.low, burden.high].map(|burden| self.convert(burden));
        Estimate {
            value,
            low: low.min(high),
            high: low.max(high),
        }
    }

    /// Change of the merit for a small change of the burden.
    pub(crate) fn merit_change(&self, burden: f64, change: f64) -> f64 {
        match self {
            Self::Lightest => change,
            Self::Highest(_) => -change / (burden * burden),
        }
    }

    /// How much worse the merit is at one burden than at another.
    pub(crate) fn gap(&self, burden: f64, best: f64) -> f64 {
        match self {
            Self::Lightest => burden - best,
            Self::Highest(_) => 1.0 / best - 1.0 / burden,
        }
    }
}

#[cfg(test)]
mod tests {
    use num_dual::Dual64;

    use super::*;

    /// The slopes of `payload * distance / energy` are known.
    #[test]
    fn a_score_carries_the_gradient_of_its_formula() {
        let goal = Goal::Highest(Score::new(|flown| {
            flown.payload_mass * flown.distance / flown.energy_used
        }));
        let flown = Flown {
            takeoff_mass: Dual64::new(7.0, 0.5),
            payload_mass: Dual64::new(2.0, 0.1),
            distance: Dual64::new(100e3, 3e3),
            flight_time: Dual64::new(3600.0, 0.0),
            airspeed: Dual64::new(30.0, 0.0),
            energy_used: Dual64::new(1.5e6, 1e5),
            stored_energy: Dual64::new(2e6, 0.0),
            wing_span: Dual64::new(2.6, 0.0),
            wing_area: Dual64::new(0.7, 0.0),
        };
        let score: f64 = 2.0 * 100e3 / 1.5e6;
        assert!((goal.merit(&flown.values()) - score).abs() < 1e-12);
        let burden = goal.log_burden(&flown);
        assert!((burden.re + score.ln()).abs() < 1e-12);
        let slope = -(0.1 / 2.0 + 3e3 / 100e3 - 1e5 / 1.5e6);
        assert!((burden.eps - slope).abs() < 1e-8, "{}", burden.eps);
    }
}
