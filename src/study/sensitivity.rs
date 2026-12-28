//! How much the merit of an aircraft changes with each number that went in.

use super::uncertainty::Input;
use crate::design::Concept;
use crate::material::Bound;
use crate::optimize::multipliers;
use crate::parallel::try_in_parallel;
use crate::sizing::{Aircraft, Brief, Models, Problem, SizingError};
use serde::Serialize;

/// How much the takeoff mass or the score changes with one number.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Sensitivity {
    /// A number of the brief, such as `stall speed`, or one that the models read, such as
    /// `battery.energy_per_mass`.
    pub name: String,
    /// Empty for a ratio.
    pub unit: String,
    pub value: f64,
    /// Change of the merit for one more unit, if the design adapts.
    pub per_unit: f64,
}

impl Sensitivity {
    /// Change of the merit when the number is 1% larger.
    pub fn per_percent(&self) -> f64 {
        self.per_unit * self.value * 0.01
    }
}

/// A number of the brief that the user can change.
pub(super) struct Number {
    pub name: &'static str,
    pub unit: &'static str,
    /// `None` when the brief does not have it.
    place: fn(&mut Brief) -> Option<&mut f64>,
}

impl Number {
    pub fn read(&self, brief: &Brief) -> Option<f64> {
        (self.place)(&mut brief.clone()).copied()
    }

    /// The brief with another value of this number.
    pub fn set(&self, brief: &Brief, value: f64) -> Brief {
        let mut brief = brief.clone();
        if let Some(place) = (self.place)(&mut brief) {
            *place = value;
        }
        brief
    }
}

macro_rules! numbers {
    ($($name:literal, $unit:literal, $($field:ident).+ $(($limit:ident))?;)*) => {
        &[$(Number {
            name: $name,
            unit: $unit,
            place: |brief| numbers!(@place brief, $($field).+ $(, $limit)?),
        }),*]
    };
    (@place $brief:ident, $($field:ident).+) => { Some(&mut $brief.$($field).+) };
    (@place $brief:ident, $($field:ident).+, $limit:ident) => { $brief.$($field).+.as_mut() };
}

pub(super) const NUMBERS: &[Number] = numbers! {
    "payload mass", "kg", mission.payload.mass;
    "distance", "m", mission.distance;
    "time limit", "s", mission.time_limit;
    "headwind", "m/s", mission.headwind;
    "stall speed", "m/s", mission.stall_speed;
    "climb rate", "m/s", mission.climb_rate;
    "climb height", "m", mission.climb_height;
    "battery reserve", "", mission.battery_reserve;
    "takeoff mass limit", "kg", mission.max_takeoff_mass (optional);
    "wing span limit", "m", mission.max_wing_span (optional);
    "avionics mass", "kg", avionics.mass;
    "avionics power", "W", avionics.power;
    "flap mass", "kg", avionics.flap_mass;
    "battery voltage", "V", battery_voltage;
    "static margin", "chord", rules.static_margin;
    "manoeuvre load", "g", rules.manoeuvre_factor;
    "gust speed", "m/s", rules.gust_speed;
    "safety factor", "", rules.safety_factor;
    "landing load", "g", rules.landing_factor;
    "stall margin", "", rules.stall_margin;
    "speed margin", "", rules.speed_margin;
    "wing twist", "rad", rules.wing_twist;
    "twist-off margin", "", rules.twist_off_margin;
    "tail volume", "", rules.tail_volume;
    "fin volume", "", rules.fin_volume;
    "boom slope", "rad", rules.boom_slope;
    "greatest tail lift", "", rules.tail_max_lift;
    "propeller over body width", "", rules.propeller_to_body;
    "tail cone length", "body widths", rules.tail_cone;
    "propeller tip speed", "m/s", rules.tip_speed;
};

/// How much the merit of `aircraft` changes with each number of the brief, and with each
/// number of the models that has a range. The largest change for 1% comes first.
///
/// `aircraft` must be the best of its concept, as sizing gives it. The result is `None` when
/// the merit does not change smoothly there.
///
/// At the best aircraft, a requirement that becomes a little harder costs its multiplier
/// times how much harder it became. The dimensions adapt, but that has no effect of its own.
pub fn sensitivities(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    aircraft: &Aircraft,
) -> Result<Option<Vec<Sensitivity>>, SizingError> {
    let problem = Problem::new(brief, concept, models)?;
    let near = problem.nearest(&aircraft.unknowns);
    let multipliers_at = |x: &[f64]| multipliers(&problem.values(x)?, x, problem.bounds());
    // The search may have stopped a little short of the best aircraft.
    let found = multipliers_at(&near)
        .map(|multipliers| (near.clone(), multipliers))
        .or_else(|| {
            let best = problem.search_near(&near)?;
            let multipliers = multipliers_at(&best.x)?;
            Some((best.x, multipliers))
        });
    let Some((x, multipliers)) = found else {
        return Ok(None);
    };
    let nominal = problem.aircraft(&x)?;

    // The burden of the best aircraft for another brief and other models, as a logarithm and
    // up to a constant. It holds for small changes.
    let log_burden = |brief: &Brief, models: &Models| -> Result<Option<f64>, SizingError> {
        let problem = match Problem::new(brief, concept, models) {
            Ok(problem) => problem,
            // The brief may be at the edge of what a mission allows.
            Err(SizingError::Brief(_)) => return Ok(None),
            Err(error) => return Err(error),
        };
        let moved = problem.aircraft(&x)?;
        let excesses = moved.requirements.iter().map(|r| r.excess);
        let paid = multipliers
            .iter()
            .zip(excesses)
            .map(|(m, excess)| m * excess);
        Ok(Some(moved.log_burden + paid.sum::<f64>()))
    };
    let here = log_burden(brief, models)?.expect("the brief is the one of the aircraft");
    let merit = brief.goal.merit(&nominal.flown);
    // From two values of a number on either side, and the burdens there.
    let slope = |value: f64, ends: [(f64, Option<f64>); 2]| {
        let [low, high] = ends.map(|(at, burden)| burden.map_or((value, here), |b| (at, b)));
        let rise = if low.0 == high.0 {
            0.0
        } else {
            (high.1 - low.1) / (high.0 - low.0)
        };
        brief.goal.merit_change(merit, rise)
    };

    const STEP: f64 = 1e-4;
    let of_brief = NUMBERS
        .iter()
        .filter_map(|number| Some((number, number.read(brief)?)));
    let mut list = try_in_parallel(
        &of_brief.collect::<Vec<_>>(),
        |&(number, value)| -> Result<_, SizingError> {
            let step = STEP * if value == 0.0 { 1.0 } else { value };
            let at = |value: f64| -> Result<_, SizingError> {
                Ok((value, log_burden(&number.set(brief, value), models)?))
            };
            Ok(Sensitivity {
                name: number.name.to_owned(),
                unit: number.unit.to_owned(),
                value,
                per_unit: slope(value, [at(value - step)?, at(value + step)?]),
            })
        },
    )?;
    list.extend(try_in_parallel(
        &Input::all(brief, models, &[concept]),
        |input| -> Result<_, SizingError> {
            let property = input.property(brief, models);
            let at = |bound: Bound| -> Result<_, SizingError> {
                let (mut brief, mut models) = (brief.clone(), models.clone());
                input.shift(bound, STEP, &mut brief, &mut models)?;
                let value = input.property(&brief, &models).estimate.value;
                Ok((value, log_burden(&brief, &models)?))
            };
            let value = property.estimate.value;
            Ok(Sensitivity {
                name: input.name.clone(),
                unit: property.unit.clone(),
                value,
                per_unit: slope(value, [at(Bound::Low)?, at(Bound::High)?]),
            })
        },
    )?);
    list.retain(|sensitivity| sensitivity.per_unit != 0.0);
    list.sort_by(|a, b| b.per_percent().abs().total_cmp(&a.per_percent().abs()));
    Ok(Some(list))
}
