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
use crate::aero::Drag;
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
    /// Of the body in cruise, without booms, in newtons.
    BodyDrag,
    /// The most that the aircraft can lift at the stall speed, in newtons.
    StallLift,
    /// What the flight takes out of the battery, in joules, with the propeller at the speed
    /// that holds the airspeed.
    Energy,
    /// Bending stiffness of the wing, divided by what the formulas give for the same parts.
    WingBending,
    /// Twist stiffness of the wing, divided by what the formulas give for the same parts.
    WingTwist,
    /// The lift at which the first part of the wing fails, divided by what the formulas give for
    /// the same parts.
    WingStrength,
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
    #[error("the better drag of the whole aircraft already covers its body. Give one of them")]
    BodyTwice,
    #[error("a better number must be above zero, and not {0}")]
    NotPositive(f64),
    #[error("each design needs its own better numbers, so {wanted} lists and not {given}")]
    WrongCount { wanted: usize, given: usize },
    #[error("the propeller of the design cannot hold it against a drag of {0:.3} N")]
    TooMuchDrag(f64),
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
    /// The models to compare the numbers with, when they are not those of the sizing. See
    /// [`Corrections::shift`].
    models: Option<Arc<(Properties, Models)>>,
}

impl Corrections {
    /// Adds better numbers for one design. `brief` is what the design was sized for.
    ///
    /// The design is an aircraft from sizing, or one near it. The models then agree exactly
    /// with the numbers of the last design. The designs before it tell how a correction
    /// changes with the dimensions, by a factor of 1.5 at most. To say how it changes with the
    /// wing span, for example, first give numbers for the same aircraft with a shorter wing.
    ///
    /// A correction also applies to other concepts, unless they do not have the part.
    pub fn add(
        &mut self,
        brief: &Brief,
        concept: Concept,
        design: &Unknowns<f64>,
        numbers: Vec<BetterNumber>,
    ) {
        let mut uncorrected = Brief {
            corrections: Self::default(),
            goal: Goal::Lightest,
            ..brief.clone()
        };
        // The numbers belong to the design as it flew, also where a score opens the mission.
        uncorrected.mission.payload.mass = design.payload_mass;
        uncorrected.mission.distance = design.distance;
        self.0.push(Check {
            brief: Arc::new(uncorrected),
            concept,
            unknowns: *design,
            numbers,
            models: None,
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
    /// The aircraft of each round. The first one has only the corrections that the
    /// brief came with.
    pub rounds: Vec<Outcome>,
    /// The brief with every correction.
    pub brief: Brief,
    /// Whether the takeoff mass or the score stayed the same in the last round.
    pub settled: bool,
}

/// Sizes an aircraft, corrects the models with better numbers for it, and sizes again, until
/// its takeoff mass or score stays the same or `rounds` are over.
///
/// Each round calls `numbers` once with the brief as it is corrected so far and a list of designs,
/// so that it can work on them side by side. It gives the better numbers for each. A list with no
/// numbers leaves the design out.
///
/// The last design is the aircraft. The others have a slightly different value of one dimension in
/// `along`, such as `wing_span`, that the brief leaves open. They tell how a correction changes
/// with the dimension. Without them, the aircraft that stays the same need not be the best one.
pub fn refine<E: From<SizingError>>(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
    rounds: usize,
    along: &[&str],
    mut numbers: impl FnMut(&Brief, &[Unknowns<f64>]) -> Result<Vec<Vec<BetterNumber>>, E>,
) -> Result<Refined, E> {
    /// Largest change of the burden between two rounds that count as the same.
    const SETTLED: f64 = 1e-3;
    let mut brief = brief.clone();
    let mut found: Vec<Outcome> = Vec::new();
    let mut last: Option<f64> = None;
    let mut settled = false;
    loop {
        let outcome = size(&brief, concept, models, starts)?;
        found.push(outcome.clone());
        let Outcome::Solved(aircraft) = outcome else {
            break;
        };
        settled = last.is_some_and(|last| (aircraft.log_burden - last).abs() < SETTLED);
        if settled || found.len() >= rounds {
            break;
        }
        last = Some(aircraft.log_burden);
        let given = brief.given();
        let mut designs = Vec::new();
        for name in along {
            if given.get(name).is_some_and(Option::is_some) {
                continue;
            }
            designs.extend(beside(&brief, concept, models, &aircraft.unknowns, name)?);
        }
        designs.push(aircraft.unknowns);
        let better = numbers(&brief, &designs)?;
        if better.len() != designs.len() {
            let error = CorrectionError::WrongCount {
                wanted: designs.len(),
                given: better.len(),
            };
            return Err(SizingError::from(error).into());
        }
        for (design, numbers) in designs.iter().zip(better) {
            brief.correct(concept, design, numbers);
        }
    }
    Ok(Refined {
        rounds: found,
        brief,
        settled,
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

/// Largest change of the logarithm of a correction away from the last design, which is a
/// factor of 1.5. An assumption. Slopes from designs that lie close together say little about
/// an aircraft far from them.
const REACH: f64 = 0.4;

impl Corrections {
    /// The part with a better mass that a line of the mass list belongs to.
    pub(crate) fn better_mass_for(&self, line: &str) -> Option<&str> {
        let mut numbers = self.0.iter().flat_map(|check| &check.numbers);
        numbers.find_map(|number| match &number.quantity {
            Quantity::Mass(part) if covers(part, line) => Some(&**part),
            _ => None,
        })
    }

    /// Moves a constant that is not common to all concepts. `properties` and `models` still
    /// have the old value. A design of a concept that `affects` leaves out keeps it, because
    /// an error in one airfoil says nothing about a design with another.
    pub(crate) fn shift(
        &mut self,
        properties: &Properties,
        models: &Models,
        affects: impl Fn(Concept) -> bool,
        shift: impl Fn(&mut Properties, &mut Models) -> Result<(), SizingError>,
    ) -> Result<(), SizingError> {
        for check in &mut self.0 {
            match (&mut check.models, affects(check.concept)) {
                (None, true) | (Some(_), false) => {}
                (None, false) => {
                    check.models = Some(Arc::new((properties.clone(), models.clone())));
                }
                (Some(own), true) => {
                    let (properties, models) = Arc::make_mut(own);
                    shift(properties, models)?;
                }
            }
        }
        Ok(())
    }

    /// Works out what `models` say about each design, and fits a correction to every
    /// quantity.
    pub(crate) fn fit(
        &self,
        properties: &Properties,
        models: &Models,
    ) -> Result<Vec<Correction>, SizingError> {
        let mut fitted = self.fit_some(properties, models, None)?;
        let has = |quantity| fitted.iter().any(|own| own.quantity == quantity);
        if has(Quantity::Drag) && has(Quantity::BodyDrag) {
            return Err(CorrectionError::BodyTwice.into());
        }
        let energy = self.fit_some(properties, models, Some(&fitted))?;
        fitted.extend(energy);
        for whole in &fitted {
            for part in &fitted {
                if let (Quantity::Mass(whole), Quantity::Mass(part)) =
                    (&whole.quantity, &part.quantity)
                    && whole != part
                    && covers(whole, part)
                {
                    return Err(CorrectionError::Overlap(whole.clone()).into());
                }
            }
        }
        Ok(fitted)
    }

    /// Fits every quantity but the energy, or only the energy when the others are there. The
    /// energy depends on the drag. A better number for it belongs to level flight, where the
    /// thrust is the better drag, and the models must work it out for the same thrust.
    /// Otherwise more drag would count twice.
    fn fit_some(
        &self,
        properties: &Properties,
        models: &Models,
        others: Option<&[Correction]>,
    ) -> Result<Vec<Correction>, SizingError> {
        let mut known: Vec<(&BetterNumber, Vec<Point>)> = Vec::new();
        for check in &self.0 {
            let wanted =
                |number: &&BetterNumber| (number.quantity == Quantity::Energy) == others.is_some();
            if !check.numbers.iter().any(|number| wanted(&number)) {
                continue;
            }
            let (properties, models) = match check.models.as_deref() {
                Some((properties, models)) => (properties, models),
                None => (properties, models),
            };
            let brief = Brief {
                properties: properties.clone(),
                ..(*check.brief).clone()
            };
            let problem = Problem::new(&brief, check.concept, models)?;
            let mut design = check.unknowns;
            problem.check(&design)?;
            let x = DVector::from_vec(problem.scaled(&design));
            let mut aircraft = problem.evaluate(&design)?;
            if let Some(others) = others {
                let drag = corrected_drag(aircraft.performance.drag, others, x.as_slice());
                design.cruise_shaft_speed = problem.level_shaft_speed(&design, drag.total())?;
                aircraft = problem.evaluate(&design)?;
            }
            for number in check.numbers.iter().filter(wanted) {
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
            Self::BodyDrag => Ok(performance.drag.body),
            Self::StallLift => Ok(performance.stall.lift()),
            Self::Energy => Ok(performance.energy_used),
            Self::WingBending | Self::WingTwist | Self::WingStrength => Ok(1.0),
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
        let change = steps
            .zip(&self.slopes)
            .map(|(step, slope)| step * *slope)
            .fold(T::from(0.0), |sum, term| sum + term);
        ((change / REACH).tanh() * REACH + self.last.log_ratio).exp()
    }
}

/// The ratio of a quantity other than a mass, for the design with the unknowns `x`.
pub(crate) fn ratio<T: Scalar>(corrections: &[Correction], quantity: &Quantity, x: &[T]) -> T {
    corrections
        .iter()
        .find(|correction| correction.quantity == *quantity)
        .map_or(T::from(1.0), |correction| correction.ratio(x))
}

/// A better drag of the body says nothing about the fittings on it, so they keep their drag.
pub(crate) fn corrected_drag<T: Scalar>(
    drag: Drag<T>,
    corrections: &[Correction],
    x: &[T],
) -> Drag<T> {
    let corrected = Drag {
        body: drag.body * ratio(corrections, &Quantity::BodyDrag, x),
        ..drag
    };
    corrected.scaled(ratio(corrections, &Quantity::Drag, x))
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
