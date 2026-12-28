//! Better numbers for a design, which correct what the models calculate.
//!
//! A better number can come from a scale, a wind tunnel, a flight log, or a slower and more
//! exact program. It belongs to one design. Sizing compares it with what the models
//! calculate for that design, and carries the ratio to the designs that it tries.
//!
//! Size, get better numbers for the aircraft, give them to [`Brief::correct`], and size
//! again. After a few rounds the aircraft stops changing, and then the better numbers are
//! the ones that belong to it. [`refine`] does this for numbers that a program can work out.

use std::sync::Arc;

use nalgebra::{DMatrix, DVector};
use thiserror::Error;

use crate::Scalar;
use crate::design::Concept;
use crate::goal::Goal;
use crate::mass::{Basis, MassItem, MassList, SourceId};
use crate::material::Properties;
use crate::sizing::{
    Aircraft, Brief, Models, Outcome, Problem, SizingError, Unknowns, evaluate, size,
};

/// What the models can be corrected in.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Quantity {
    /// Of one line of the mass list, such as `wing spar`, or of every line of a component,
    /// such as `wing`.
    Mass(String),
    /// Of the whole aircraft in cruise, in newtons.
    Drag,
    /// The most that the aircraft can lift at the stall speed, in newtons.
    StallLift,
    /// What the flight takes out of the battery, in joules.
    Energy,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BetterNumber {
    pub quantity: Quantity,
    pub value: f64,
    pub source: SourceId,
}

#[derive(Debug, Clone, PartialEq, Error)]
pub enum CorrectionError {
    #[error("the mass list has nothing named `{0}`")]
    NoSuchPart(String),
    #[error("one better mass is for `{0}`, and another for a part of it")]
    Overlap(String),
    #[error("the mass of `{0}` comes from the brief. Change it there")]
    Given(String),
    #[error("no dimension is named `{0}`")]
    NoSuchDimension(String),
    #[error("a better number must be above zero, and not {0}")]
    NotPositive(f64),
}

/// The designs that have better numbers.
#[derive(Debug, Clone, Default)]
pub struct Corrections(Vec<Check>);

/// One design, and what is known about it.
#[derive(Debug, Clone)]
struct Check {
    /// What the design was sized for, without corrections and without a score.
    brief: Arc<Brief>,
    concept: Concept,
    unknowns: Unknowns<f64>,
    numbers: Vec<BetterNumber>,
}

impl Corrections {
    /// Adds better numbers for one design. `brief` is what the design was sized for.
    ///
    /// The design is an aircraft from sizing, or one near it. The models then agree exactly
    /// with the numbers of the last design. The designs before it tell how a correction
    /// changes with the dimensions. To say how it changes with the wing span, for example,
    /// first give numbers for the same aircraft with a shorter wing.
    ///
    /// A correction also applies to other concepts, unless they do not have the part.
    pub fn add(
        &mut self,
        brief: &Brief,
        concept: Concept,
        design: &Unknowns<f64>,
        numbers: Vec<BetterNumber>,
    ) {
        let uncorrected = Brief {
            corrections: Self::default(),
            goal: Goal::Lightest,
            ..brief.clone()
        };
        self.0.push(Check {
            brief: Arc::new(uncorrected),
            concept,
            unknowns: *design,
            numbers,
        });
    }
}

impl Brief {
    /// Corrects the models with better numbers for one design of this brief. See
    /// [`Corrections::add`].
    pub fn correct(
        &mut self,
        concept: Concept,
        design: &Unknowns<f64>,
        numbers: Vec<BetterNumber>,
    ) {
        let mut corrections = std::mem::take(&mut self.corrections);
        corrections.add(self, concept, design, numbers);
        self.corrections = corrections;
    }
}

/// What [`refine`] finds.
#[derive(Debug, Clone)]
pub struct Refined {
    /// The aircraft of each round. The first one has no corrections.
    pub rounds: Vec<Outcome>,
    /// The brief with every correction.
    pub brief: Brief,
}

/// Sizes an aircraft, corrects the models with better numbers for it, and sizes again, until
/// the aircraft stays the same or `rounds` are over.
///
/// `numbers` gives the better numbers for a design. Each round asks for them once for the
/// aircraft, and once for a slightly different value of each dimension in `along`, such as
/// `wing_span`. That tells how a correction changes with the dimension. Without it, the
/// aircraft that stays the same need not be the best one.
pub fn refine<E: From<SizingError>>(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
    rounds: usize,
    along: &[&str],
    mut numbers: impl FnMut(&Unknowns<f64>) -> Result<Vec<BetterNumber>, E>,
) -> Result<Refined, E> {
    /// Largest change of the burden between two rounds that count as the same.
    const SETTLED: f64 = 1e-3;
    let mut brief = brief.clone();
    let mut found: Vec<Outcome> = Vec::new();
    let mut last: Option<f64> = None;
    loop {
        let outcome = size(&brief, concept, models, starts)?;
        found.push(outcome.clone());
        let Outcome::Solved(aircraft) = outcome else {
            break;
        };
        let settled = last.is_some_and(|last| (aircraft.log_burden - last).abs() < SETTLED);
        if settled || found.len() >= rounds {
            break;
        }
        last = Some(aircraft.log_burden);
        for name in along {
            if let Some(near) = beside(&brief, concept, models, &aircraft.unknowns, name)? {
                brief.correct(concept, &near, numbers(&near)?);
            }
        }
        let design = &aircraft.unknowns;
        brief.correct(concept, design, numbers(design)?);
    }
    Ok(Refined {
        rounds: found,
        brief,
    })
}

/// The design with a slightly smaller or larger value of one dimension. `None` when the models
/// cover neither.
fn beside(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    design: &Unknowns<f64>,
    name: &str,
) -> Result<Option<Unknowns<f64>>, SizingError> {
    for step in [0.95, 1.05] {
        let mut near = *design;
        *near
            .get_mut(name)
            .ok_or_else(|| CorrectionError::NoSuchDimension(name.to_owned()))? *= step;
        if evaluate(brief, concept, models, &near).is_ok() {
            return Ok(Some(near));
        }
    }
    Ok(None)
}

/// One design with a better number.
struct Point {
    /// Every unknown, as the optimizer sees it.
    x: DVector<f64>,
    /// Logarithm of the better number divided by the calculated one.
    log_ratio: f64,
}

/// A better number divided by the calculated one, for every design.
pub(crate) struct Correction {
    quantity: Quantity,
    source: SourceId,
    last: Point,
    /// Change of the logarithm with each unknown.
    slopes: DVector<f64>,
}

impl Corrections {
    /// Works out what `models` say about each design, and fits a correction to every
    /// quantity.
    pub(crate) fn fit(
        &self,
        properties: &Properties,
        models: &Models,
    ) -> Result<Vec<Correction>, SizingError> {
        let mut known: Vec<(&BetterNumber, Vec<Point>)> = Vec::new();
        for check in &self.0 {
            let brief = Brief {
                properties: properties.clone(),
                ..(*check.brief).clone()
            };
            let problem = Problem::new(&brief, check.concept, models)?;
            let aircraft = problem.evaluate(&check.unknowns)?;
            let x = DVector::from_vec(problem.scaled(&check.unknowns));
            for number in &check.numbers {
                if !(number.value.is_finite() && number.value > 0.0) {
                    return Err(CorrectionError::NotPositive(number.value).into());
                }
                let calculated = number.quantity.calculated(&aircraft)?;
                let point = Point {
                    x: x.clone(),
                    log_ratio: (number.value / calculated).ln(),
                };
                match known
                    .iter_mut()
                    .find(|(n, _)| n.quantity == number.quantity)
                {
                    Some((last, points)) => {
                        *last = number;
                        points.push(point);
                    }
                    None => known.push((number, vec![point])),
                }
            }
        }
        for (whole, _) in &known {
            for (part, _) in &known {
                if let (Quantity::Mass(whole), Quantity::Mass(part)) =
                    (&whole.quantity, &part.quantity)
                    && whole != part
                    && covers(whole, part)
                {
                    return Err(CorrectionError::Overlap(whole.clone()).into());
                }
            }
        }
        let fitted = known.into_iter().map(|(number, mut points)| {
            let last = points.pop().expect("every quantity has a point");
            Correction {
                quantity: number.quantity.clone(),
                source: number.source.clone(),
                slopes: slopes(&last, &points),
                last,
            }
        });
        Ok(fitted.collect())
    }
}

/// The smallest slopes that lead from the last design to the ones before it.
///
/// A design counts less when it is very near, because better numbers are not exact, and when
/// it is far away, because the correction need not follow a straight line that far.
fn slopes(last: &Point, before: &[Point]) -> DVector<f64> {
    /// Of a better number, as a share.
    const NOISE: f64 = 0.01;
    let steps = DMatrix::from_fn(before.len(), last.x.len(), |row, column| {
        before[row].x[column] - last.x[column]
    });
    let changes = DVector::from_fn(before.len(), |row, _| {
        before[row].log_ratio - last.log_ratio
    });
    let doubt = DVector::from_fn(before.len(), |row, _| {
        NOISE.powi(2) + steps.row(row).norm_squared().powi(2)
    });
    let weights = (&steps * steps.transpose() + DMatrix::from_diagonal(&doubt))
        .cholesky()
        .expect("the doubt makes the matrix positive")
        .solve(&changes);
    steps.transpose() * weights
}

impl Quantity {
    /// What the models say.
    fn calculated(&self, aircraft: &Aircraft) -> Result<f64, CorrectionError> {
        let performance = &aircraft.performance;
        match self {
            Self::Mass(part) => {
                let items = &aircraft.masses.items;
                let mut mass = 0.0;
                for item in items.iter().filter(|item| covers(part, &item.name.0)) {
                    if matches!(item.basis, Basis::Sourced(_)) {
                        return Err(CorrectionError::Given(part.clone()));
                    }
                    mass += item.mass;
                }
                if mass > 0.0 {
                    Ok(mass)
                } else {
                    Err(CorrectionError::NoSuchPart(part.clone()))
                }
            }
            Self::Drag => Ok(performance.drag.total()),
            Self::StallLift => Ok(performance.stall.lift()),
            Self::Energy => Ok(performance.energy_used),
        }
    }
}

/// Whether the line `name` of a mass list is `part`, or belongs to it.
fn covers(part: &str, name: &str) -> bool {
    name.strip_prefix(part)
        .is_some_and(|rest| rest.is_empty() || rest.starts_with(' '))
}

impl Correction {
    fn ratio<T: Scalar>(&self, x: &[T]) -> T {
        let steps = x.iter().zip(&self.last.x).map(|(x, at)| *x - *at);
        let change = steps.zip(&self.slopes).map(|(step, slope)| step * *slope);
        (change.fold(T::from(0.0), |sum, term| sum + term) + self.last.log_ratio).exp()
    }
}

/// The ratio of a quantity other than a mass, for the design with the unknowns `x`.
pub(crate) fn ratio<T: Scalar>(corrections: &[Correction], quantity: &Quantity, x: &[T]) -> T {
    corrections
        .iter()
        .find(|correction| correction.quantity == *quantity)
        .map_or(T::from(1.0), |correction| correction.ratio(x))
}

/// Replaces the lines of each corrected part with one line for the whole part.
pub(crate) fn correct_masses<T: Scalar>(
    corrections: &[Correction],
    list: &mut MassList<T>,
    x: &[T],
) {
    for correction in corrections {
        let Quantity::Mass(name) = &correction.quantity else {
            continue;
        };
        let covered = |item: &MassItem<T>| covers(name, &item.name.0);
        let Some(first) = list.items.iter().position(covered) else {
            continue;
        };
        let part = MassList {
            items: list.items.extract_if(.., |item| covered(item)).collect(),
        };
        let Some(position) = part.centre_of_gravity() else {
            continue;
        };
        let item = MassItem {
            name: name.clone().into(),
            mass: part.total() * correction.ratio(x),
            position,
            basis: Basis::Sourced(correction.source.clone()),
        };
        list.items.insert(first, item);
    }
}

#[cfg(test)]
mod tests;
