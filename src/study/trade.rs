//! How takeoff mass changes with one number of the mission.

use super::cost::{MISSION, Number};
use super::{Contender, Study};
use crate::optimize::Minimum;
use crate::parallel::try_in_parallel;
use crate::sizing::{Brief, Models, Problem, SizingError};

/// Takeoff mass against one number of the mission, for each of the lightest concepts.
#[derive(Debug, Clone, PartialEq)]
pub struct Trade {
    pub name: &'static str,
    pub unit: &'static str,
    /// The number as the brief gives it.
    pub value: f64,
    /// From the smallest to the largest. The brief is among them.
    pub values: Vec<f64>,
    /// In the order of [`Study::ranked`].
    pub curves: Vec<Curve>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Curve {
    pub concept: String,
    /// One takeoff mass for each value of the trade. It is `None` where the search
    /// found no aircraft of the concept.
    pub masses: Vec<Option<f64>>,
}

/// Shares of the number in the brief, on each side of it and from the nearest outwards.
const BELOW: [f64; 2] = [0.9, 0.8];
const ABOVE: [f64; 2] = [1.1, 1.2];
const CONCEPTS: usize = 4;
const TRADES: usize = 3;

/// Changes the numbers of the mission that cost the lightest concepts the most, one at a
/// time, and lets every design adapt.
pub fn trades(brief: &Brief, study: &Study, models: &Models) -> Result<Vec<Trade>, SizingError> {
    let contenders = &study.ranked[..study.ranked.len().min(CONCEPTS)];
    let numbers = most_expensive(brief, contenders);
    let pairs: Vec<_> = numbers
        .iter()
        .flat_map(|number| contenders.iter().map(move |contender| (*number, contender)))
        .collect();
    let mut curves = try_in_parallel(&pairs, |(number, contender)| {
        let [below, far_below] = masses_along(number, contender, BELOW, brief, models)?;
        let [above, far_above] = masses_along(number, contender, ABOVE, brief, models)?;
        let here = Some(contender.mass.value);
        Ok::<_, SizingError>(Curve {
            concept: contender.entry.name.clone(),
            masses: vec![far_below, below, here, above, far_above],
        })
    })?
    .into_iter();

    let shares = [BELOW[1], BELOW[0], 1.0, ABOVE[0], ABOVE[1]];
    Ok(numbers
        .into_iter()
        .map(|number| {
            let value = number.read(brief);
            Trade {
                name: number.name,
                unit: number.unit,
                value,
                values: shares.map(|share| share * value).to_vec(),
                curves: curves.by_ref().take(contenders.len()).collect(),
            }
        })
        .collect())
}

/// Numbers that are zero have no share to change by.
fn most_expensive(brief: &Brief, contenders: &[Contender]) -> Vec<&'static Number> {
    let costs = contenders.iter().find_map(|c| c.costs.as_ref());
    let cost = |number: &Number| {
        costs
            .into_iter()
            .flatten()
            .find(|cost| cost.name == number.name)
            .map_or(0.0, |cost| cost.per_percent().abs())
    };
    let mut numbers: Vec<&Number> = MISSION
        .iter()
        .filter(|number| number.read(brief) != 0.0)
        .collect();
    numbers.sort_by(|a, b| cost(b).total_cmp(&cost(a)));
    numbers.truncate(TRADES);
    numbers
}

/// Each search starts from the answer of the step before. When it finds nothing, it goes
/// there in two smaller steps.
fn masses_along(
    number: &Number,
    contender: &Contender,
    shares: [f64; 2],
    brief: &Brief,
    models: &Models,
) -> Result<[Option<f64>; 2], SizingError> {
    let follow = |share: f64, start: &[f64]| -> Result<Option<Minimum>, SizingError> {
        let brief = number.set(brief, number.read(brief) * share);
        match Problem::new(&brief, contender.entry.concept, models) {
            Ok(problem) => Ok(problem.follow(start)),
            // The number went past what a mission allows.
            Err(SizingError::Mission(_)) => Ok(None),
            Err(error) => Err(error),
        }
    };
    let (mut from, mut start) = (1.0, contender.unknowns.clone());
    let mut masses = [None; 2];
    for (mass, share) in masses.iter_mut().zip(shares) {
        let mut found = follow(share, &start)?;
        if found.is_none()
            && let Some(halfway) = follow(0.5 * (from + share), &start)?
        {
            found = follow(share, &halfway.x)?;
        }
        let Some(best) = found else {
            break;
        };
        *mass = Some(best.values.objective.exp());
        (from, start) = (share, best.x);
    }
    Ok(masses)
}
