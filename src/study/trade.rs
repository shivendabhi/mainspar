//! How takeoff mass changes with one number of the mission.

use super::{Contender, NUMBERS, Number, Part, Study};
use crate::optimize::Minimum;
use crate::sizing::{Brief, Models, Problem, SizingError, in_parallel};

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
const SHARES: [[f64; 2]; 2] = [[0.9, 0.8], [1.1, 1.2]];
/// More curves than this cannot be told apart.
const CONCEPTS: usize = 4;
const TRADES: usize = 3;

/// Changes the numbers of the mission that cost the lightest concept the most, one at a
/// time, and lets every design adapt.
pub fn trades(brief: &Brief, study: &Study, models: &Models) -> Result<Vec<Trade>, SizingError> {
    let contenders = &study.ranked[..study.ranked.len().min(CONCEPTS)];
    let numbers = most_expensive(brief, contenders);
    let mut tasks = Vec::new();
    for number in &numbers {
        for contender in contenders {
            tasks.extend(SHARES.iter().map(|shares| (*number, contender, shares)));
        }
    }
    let sides = in_parallel(&tasks, |(number, contender, shares)| {
        masses_along(number, contender, **shares, brief, models)
    })
    .into_iter()
    .collect::<Result<Vec<_>, SizingError>>()?;

    let mut sides = sides.into_iter();
    Ok(numbers
        .into_iter()
        .map(|number| {
            let value = number.read(brief);
            let [below, above] = SHARES;
            let ordered = [below[1], below[0], 1.0, above[0], above[1]];
            let curves = contenders
                .iter()
                .map(|contender| {
                    let mut side = || sides.next().expect("each concept has two sides");
                    let (below, above) = (side(), side());
                    let here = Some(contender.mass.value);
                    Curve {
                        concept: contender.entry.name.clone(),
                        masses: vec![below[1], below[0], here, above[0], above[1]],
                    }
                })
                .collect();
            Trade {
                name: number.name,
                unit: number.unit,
                value,
                values: ordered.map(|share| share * value).to_vec(),
                curves,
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
    let mut numbers: Vec<&Number> = NUMBERS
        .iter()
        .filter(|number| number.part == Part::Mission && number.read(brief) != 0.0)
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
        let mut brief = brief.clone();
        *(number.place)(&mut brief) *= share;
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
