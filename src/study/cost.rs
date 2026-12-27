//! What each number of the mission and the rules costs in takeoff mass.

use crate::optimize::multipliers;
use crate::sizing::{Brief, Models, Problem, SizingError};
use crate::study::Solved;

/// How much takeoff mass one number of the mission or the rules costs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cost {
    pub name: &'static str,
    /// Empty for a ratio.
    pub unit: &'static str,
    /// The number as the brief gives it.
    pub value: f64,
    /// Kilograms of takeoff mass for one more unit, if the design adapts.
    pub per_unit: f64,
}

impl Cost {
    /// Kilograms for a number that is 1% larger.
    pub fn per_percent(&self) -> f64 {
        self.per_unit * self.value * 0.01
    }
}

/// A number of the brief that the user can change.
pub(super) struct Number {
    pub name: &'static str,
    pub unit: &'static str,
    place: fn(&mut Brief) -> &mut f64,
}

impl Number {
    pub fn read(&self, brief: &Brief) -> f64 {
        *(self.place)(&mut brief.clone())
    }

    /// The brief with another value of this number.
    pub fn set(&self, brief: &Brief, value: f64) -> Brief {
        let mut brief = brief.clone();
        *(self.place)(&mut brief) = value;
        brief
    }
}

macro_rules! numbers {
    ($($name:literal, $unit:literal, $part:ident.$($field:ident).+;)*) => {
        &[$(Number {
            name: $name,
            unit: $unit,
            place: |brief| &mut brief.$part.$($field).+,
        }),*]
    };
}

pub(super) const MISSION: &[Number] = numbers! {
    "payload mass", "kg", mission.payload.mass;
    "distance", "m", mission.distance;
    "time limit", "s", mission.time_limit;
    "headwind", "m/s", mission.headwind;
    "stall speed", "m/s", mission.stall_speed;
    "climb rate", "m/s", mission.climb_rate;
    "climb height", "m", mission.climb_height;
    "battery reserve", "", mission.battery_reserve;
};

pub(super) const RULES: &[Number] = numbers! {
    "static margin", "chord", rules.static_margin;
    "manoeuvre load", "g", rules.manoeuvre_factor;
    "gust speed", "m/s", rules.gust_speed;
    "safety factor", "", rules.safety_factor;
    "landing load", "g", rules.landing_factor;
    "speed margin", "", rules.speed_margin;
    "tail volume", "", rules.tail_volume;
    "fin volume", "", rules.fin_volume;
    "boom slope", "rad", rules.boom_slope;
    "greatest tail lift", "", rules.tail_max_lift;
    "propeller over body width", "", rules.propeller_to_body;
    "tail cone length", "body widths", rules.tail_cone;
    "propeller tip speed", "m/s", rules.tip_speed;
};

impl Solved {
    /// From the most expensive number to the cheapest. `None` when the mass does not change
    /// smoothly.
    ///
    /// At the lightest aircraft, a small change of a requirement costs its multiplier times
    /// how much harder it became. The dimensions adapt, but that has no effect of its own.
    pub(super) fn costs(
        &self,
        brief: &Brief,
        models: &Models,
    ) -> Result<Option<Vec<Cost>>, SizingError> {
        let problem = Problem::new(brief, self.entry.concept, models)?;
        let multipliers_at = |x: &[f64]| multipliers(&problem.values(x)?, x, problem.bounds());
        // The search may have stopped a little short of the lightest aircraft.
        let found = multipliers_at(&self.x)
            .map(|multipliers| (self.x.clone(), multipliers))
            .or_else(|| {
                let best = problem.search_near(&self.x)?;
                let multipliers = multipliers_at(&best.x)?;
                Some((best.x, multipliers))
            });
        let Some((x, multipliers)) = found else {
            return Ok(None);
        };

        let nominal = problem.aircraft(&x)?.requirements;
        let mut costs = Vec::new();
        for number in MISSION.iter().chain(RULES) {
            let value = number.read(brief);
            let step = 1e-4 * if value == 0.0 { 1.0 } else { value };
            // The brief may be at the edge of what a mission allows. Then only one side of
            // the number has a value.
            let requirements_at = |moved: f64| match Problem::new(
                &number.set(brief, moved),
                self.entry.concept,
                models,
            ) {
                Ok(problem) => Ok((moved, problem.aircraft(&x)?.requirements)),
                Err(SizingError::Mission(_)) => Ok((value, nominal.clone())),
                Err(error) => Err(error),
            };
            let (low, easier) = requirements_at(value - step)?;
            let (high, harder) = requirements_at(value + step)?;
            if low == high {
                continue;
            }
            let rise: f64 = multipliers
                .iter()
                .zip(harder.iter().zip(&easier))
                .map(|(multiplier, (harder, easier))| multiplier * (harder.excess - easier.excess))
                .sum();
            // The multipliers are for the logarithm of the mass.
            let per_unit = self.mass * rise / (high - low);
            if per_unit != 0.0 {
                costs.push(Cost {
                    name: number.name,
                    unit: number.unit,
                    value,
                    per_unit,
                });
            }
        }
        costs.sort_by(|a, b| b.per_percent().abs().total_cmp(&a.per_percent().abs()));
        Ok(Some(costs))
    }
}
