//! Finds the lightest aircraft of one concept that flies a mission.
//!
//! Angle of attack, tail angle, and shaft speeds are unknowns next to the dimensions.
//! The takeoff mass is what the wing holds up in cruise. The optimizer closes every loop
//! while it improves the design, so nothing iterates inside.

mod model;

use std::cell::RefCell;
use std::sync::atomic::{AtomicUsize, Ordering};

use nalgebra::SVector;
use num_dual::{DualNum, DualSVec64};
use thiserror::Error;

pub(crate) use model::BRIEF;
pub use model::{Avionics, Brief, Measure, Requirement};

use crate::aero::{AeroError, Aerodynamics};
use crate::design::{Concept, Outcome, Sized};
use crate::material::PropertyError;
use crate::mission::MissionError;
use crate::optimize::{Minimum, TOLERANCE, Values, meet_constraints, minimize};
use crate::power::{PowerError, PowerModel};
use crate::structure::StructureError;
use model::{Aircraft, CAMBER, COUNT, DEMANDS, Variable, variables};

type Dual = DualSVec64<COUNT>;

/// For one search. Most need about 40.
const MAX_EVALUATIONS: usize = 150;

#[derive(Debug, Clone, PartialEq, Error)]
pub enum SizingError {
    #[error(transparent)]
    Aero(#[from] AeroError),
    #[error(transparent)]
    Power(#[from] PowerError),
    #[error(transparent)]
    Structure(#[from] StructureError),
    #[error(transparent)]
    Property(#[from] PropertyError),
    #[error(transparent)]
    Mission(#[from] MissionError),
    #[error("the wing makes no lift in cruise")]
    NoLift,
    #[error("no starting point has a value. The last one failed because {0}")]
    NoStart(Box<SizingError>),
}

/// The models that every sizing shares. Making them takes much longer than using them, so
/// make them once.
#[derive(Debug, Clone)]
pub struct Models {
    pub aerodynamics: Aerodynamics,
    pub power: PowerModel,
}

/// One search from one starting point.
#[derive(Debug, Clone, PartialEq)]
pub struct Search {
    /// The lightest aircraft found, or `None` when no point of the search met every
    /// requirement.
    pub aircraft: Option<Sized>,
    /// Points at which the search called the models.
    pub evaluations: usize,
}

/// Solves from `starts` different points, at least one, and keeps the lightest aircraft.
///
/// The outcome is the same every time. When no aircraft works, it tells which demands of
/// the mission stand in the way, and by how much.
pub fn size(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
) -> Result<Outcome, SizingError> {
    let problem = Problem::new(brief, concept, models)?;
    Ok(match problem.search(starts)? {
        Found::Lightest(x) => Outcome::Solved(Box::new(problem.sized(&x)?)),
        Found::Nothing { limiting, .. } => Outcome::DoesNotClose { limiting },
    })
}

/// The result from every starting point, to show how far the answer depends on it.
pub fn searches(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
) -> Result<Vec<Search>, SizingError> {
    let problem = Problem::new(brief, concept, models)?;
    let points = problem.starting_points(starts.max(1))?;
    in_parallel(&points, |start| {
        let (best, evaluations) = problem.solve(start);
        Ok(Search {
            aircraft: best.map(|best| problem.sized(&best.x)).transpose()?,
            evaluations,
        })
    })
    .into_iter()
    .collect()
}

/// What the searches from every starting point found.
pub(crate) enum Found {
    /// The scaled unknowns of the lightest aircraft.
    Lightest(Vec<f64>),
    /// The demands in the way, as in [`Outcome::DoesNotClose`].
    Nothing {
        limiting: Vec<Requirement<f64>>,
        /// The scaled unknowns of the aircraft that misses them by the least.
        closest: Option<Vec<f64>>,
    },
}

pub(crate) struct Problem<'a> {
    aircraft: Aircraft<'a>,
    variables: [Variable; COUNT],
    bounds: Vec<(f64, f64)>,
}

impl<'a> Problem<'a> {
    pub(crate) fn new(
        brief: &'a Brief,
        concept: Concept,
        models: &'a Models,
    ) -> Result<Self, SizingError> {
        let variables = variables(concept.lift);
        Ok(Self {
            aircraft: Aircraft::new(brief, concept, models)?,
            bounds: variables
                .iter()
                .map(|variable| {
                    (
                        variable.scaled(variable.low),
                        variable.scaled(variable.high),
                    )
                })
                .collect(),
            variables,
        })
    }

    pub(crate) fn search(&self, starts: usize) -> Result<Found, SizingError> {
        let points = self.starting_points(starts.max(1))?;
        let lightest = in_parallel(&points, |start| self.solve(start).0)
            .into_iter()
            .flatten()
            .min_by(|a, b| a.values.objective.total_cmp(&b.values.objective));
        match lightest {
            Some(best) => Ok(Found::Lightest(best.x)),
            None => self.nothing(&points),
        }
    }

    /// The lightest aircraft near the answer `x` of a slightly different problem.
    pub(crate) fn search_near(&self, x: &[f64]) -> Option<Minimum> {
        self.follow(x)
            .into_iter()
            .chain(self.solve(x).0)
            .min_by(|a, b| a.values.objective.total_cmp(&b.values.objective))
    }

    /// The same with one search in place of three. It does not cross to the other valley
    /// that [`Self::solve`] looks into.
    ///
    /// A search can circle just outside the limits, where the slope of a model changes
    /// suddenly. Then it starts again from the closest point that is inside.
    pub(crate) fn follow(&self, x: &[f64]) -> Option<Minimum> {
        /// Most searches from a known answer need about 20.
        const EVALUATIONS: usize = 40;
        let closest: RefCell<Option<(f64, Vec<f64>)>> = RefCell::new(None);
        let watched = |x: &[f64]| {
            let values = self.values(x)?;
            let miss = values.worst_violation();
            let mut closest = closest.borrow_mut();
            if closest.as_ref().is_none_or(|(least, _)| miss < *least) {
                *closest = Some((miss, x.to_vec()));
            }
            Some(values)
        };
        let (found, _) = minimize(watched, x, &self.bounds, EVALUATIONS);
        found.or_else(|| {
            let (_, near) = closest.take()?;
            let inside = meet_constraints(|x| self.values(x), &near, &self.bounds)?;
            minimize(|x| self.values(x), &inside, &self.bounds, EVALUATIONS).0
        })
    }

    /// Points of a Halton sequence inside the usual range of each variable, without
    /// those where the model has no value.
    fn starting_points(&self, count: usize) -> Result<Vec<Vec<f64>>, SizingError> {
        /// How many points to try for each one that is needed.
        const TRIES: usize = 20;
        let mut points = Vec::with_capacity(count);
        let mut failure = None;
        for index in 1..=count * TRIES {
            let point: Vec<f64> = self
                .variables
                .iter()
                .zip(PRIMES)
                .map(|(variable, base)| {
                    let (low, high) = variable.usual;
                    let (low, high) = (variable.scaled(low), variable.scaled(high));
                    // The first points of the sequence line up in large bases.
                    low + (high - low) * halton(index + SKIPPED, base)
                })
                .collect();
            match self.aircraft.evaluate(&self.in_units(&point)) {
                Ok(_) => points.push(point),
                Err(error) => failure = Some(error),
            }
            if points.len() == count {
                break;
            }
        }
        match failure {
            Some(error) if points.is_empty() => Err(SizingError::NoStart(Box::new(error))),
            _ => Ok(points),
        }
    }

    /// Searches from one starting point with little camber, and with much.
    ///
    /// Drag has a valley at each end of the camber range, because laminar flow is
    /// lost suddenly in between. One search does not cross from one to the other.
    fn solve(&self, start: &[f64]) -> (Option<Minimum>, usize) {
        let camber = &self.variables[CAMBER];
        let searches = [camber.usual.0, camber.usual.1].map(|value| {
            let mut start = start.to_vec();
            start[CAMBER] = camber.scaled(value);
            minimize(|x| self.values(x), &start, &self.bounds, MAX_EVALUATIONS)
        });
        let evaluations = searches.iter().map(|(_, count)| count).sum();
        let best = searches
            .into_iter()
            .filter_map(|(best, _)| best)
            .min_by(|a, b| a.values.objective.total_cmp(&b.values.objective));
        (best, evaluations)
    }

    fn in_units(&self, x: &[f64]) -> [f64; COUNT] {
        std::array::from_fn(|i| self.variables[i].unscaled(x[i]))
    }

    /// Unknowns in their own units, with gradients with respect to the scaled ones.
    fn seeded(&self, x: &[f64]) -> [Dual; COUNT] {
        std::array::from_fn(|i| {
            let mut slope = SVector::<f64, COUNT>::zeros();
            slope[i] = 1.0;
            let scaled = Dual::new(x[i], num_dual::Derivative::some(slope));
            self.variables[i].unscaled(scaled)
        })
    }

    /// The logarithm of takeoff mass and every requirement, with gradients.
    pub(crate) fn values(&self, x: &[f64]) -> Option<Values> {
        let state = self.aircraft.evaluate(&self.seeded(x)).ok()?;
        let slopes = |value: &Dual| -> Option<Vec<f64>> {
            let slopes = value
                .eps
                .unwrap_generic(nalgebra::Const::<COUNT>, nalgebra::U1);
            slopes
                .iter()
                .all(|slope| slope.is_finite())
                .then(|| slopes.as_slice().to_vec())
        };
        let objective = state.takeoff_mass.ln();
        Some(Values {
            objective: objective.re,
            objective_gradient: slopes(&objective)?,
            constraints: state.requirements().map(|r| r.excess.re).collect(),
            constraint_gradients: state
                .requirements()
                .map(|r| slopes(&r.excess))
                .collect::<Option<_>>()?,
        })
    }

    /// How far the aircraft misses each requirement, in the order of the constraints.
    pub(crate) fn excesses(&self, x: &[f64]) -> Result<Vec<f64>, SizingError> {
        let state = self.aircraft.evaluate(&self.in_units(x))?;
        Ok(state.requirements().map(|r| r.excess).collect())
    }

    pub(crate) fn bounds(&self) -> &[(f64, f64)] {
        &self.bounds
    }

    pub(crate) fn sized(&self, x: &[f64]) -> Result<Sized, SizingError> {
        let state = self.aircraft.evaluate(&self.in_units(x))?;
        Ok(Sized {
            requirements: state.requirements().copied().collect(),
            design: state.design,
            masses: state.masses,
            calculated: state.calculated,
            cruise: state.cruise,
            performance: state.performance,
            at_model_limit: self.at_limit(x),
        })
    }

    fn at_limit(&self, x: &[f64]) -> Vec<&'static str> {
        const TOUCHING: f64 = 1e-6;
        x.iter()
            .zip(&self.bounds)
            .zip(&self.variables)
            .filter(|((x, (low, high)), _)| *x - low < TOUCHING || high - *x < TOUCHING)
            .map(|(_, variable)| variable.name)
            .collect()
    }

    /// What stands in the way when no search found an aircraft.
    fn nothing(&self, points: &[Vec<f64>]) -> Result<Found, SizingError> {
        let Some(closest) = self.closest(points) else {
            return Ok(Found::Nothing {
                limiting: vec![],
                closest: None,
            });
        };
        let limiting = self.missed(&closest)?;
        // This search can find an aircraft that the first one missed. It stops at any that
        // works, so look for the lightest from there.
        if limiting.is_empty()
            && let (Some(best), _) = self.solve(&closest)
        {
            return Ok(Found::Lightest(best.x));
        }
        Ok(Found::Nothing {
            limiting,
            closest: Some(closest),
        })
    }

    /// Whether an aircraft near `x` meets every demand.
    pub(crate) fn flies_near(&self, x: &[f64]) -> Result<bool, SizingError> {
        match self.closest(&[x.to_vec()]) {
            Some(closest) => Ok(self.missed(&closest)?.is_empty()),
            None => Ok(false),
        }
    }

    fn missed(&self, x: &[f64]) -> Result<Vec<Requirement<f64>>, SizingError> {
        let mut demands = self.aircraft.evaluate(&self.in_units(x))?.demands.to_vec();
        demands.retain(|demand| demand.excess > TOLERANCE);
        Ok(demands)
    }

    /// Relaxes what the mission asks for, by as little in total as gives an aircraft.
    /// What that aircraft still misses is what stands in the way.
    fn closest(&self, points: &[Vec<f64>]) -> Option<Vec<f64>> {
        const LARGEST_MISS: f64 = 1e3;
        let mut bounds = self.bounds.clone();
        bounds.extend([(0.0, LARGEST_MISS); DEMANDS]);
        // After the unknowns of the aircraft comes one miss for each demand.
        let relaxed = |x: &[f64]| {
            let (x, misses) = x.split_at(COUNT);
            let mut values = self.values(x)?;
            values.objective = misses.iter().sum();
            values.objective_gradient = [vec![0.0; COUNT], vec![1.0; DEMANDS]].concat();
            for slopes in &mut values.constraint_gradients {
                slopes.extend([0.0; DEMANDS]);
            }
            for (index, miss) in misses.iter().enumerate() {
                values.constraints[index] -= miss;
                values.constraint_gradients[index][COUNT + index] = -1.0;
            }
            Some(values)
        };
        in_parallel(points, |start| {
            let values = self.values(start)?;
            // The demands come first among the constraints.
            let misses = values.constraints[..DEMANDS]
                .iter()
                .map(|miss| miss.max(0.0));
            let start: Vec<f64> = start.iter().copied().chain(misses).collect();
            minimize(relaxed, &start, &bounds, MAX_EVALUATIONS).0
        })
        .into_iter()
        .flatten()
        .min_by(|a, b| a.values.objective.total_cmp(&b.values.objective))
        .map(|closest| closest.x[..COUNT].to_vec())
    }
}

const PRIMES: [usize; 24] = [
    2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73, 79, 83, 89,
];
const SKIPPED: usize = 100;

/// Point `index` of the Halton sequence, which fills the range evenly.
fn halton(mut index: usize, base: usize) -> f64 {
    let (mut value, mut digit) = (0.0, 1.0);
    while index > 0 {
        digit /= base as f64;
        value += digit * (index % base) as f64;
        index /= base;
    }
    value
}

/// Runs `work` on every item, on all processors, and keeps the order.
pub(crate) fn in_parallel<I: Sync, O: Send>(items: &[I], work: impl Fn(&I) -> O + Sync) -> Vec<O> {
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    let next = AtomicUsize::new(0);
    let mut results: Vec<(usize, O)> = std::thread::scope(|scope| {
        let workers: Vec<_> = (0..threads.min(items.len()))
            .map(|_| {
                scope.spawn(|| {
                    let mut done = Vec::new();
                    loop {
                        let index = next.fetch_add(1, Ordering::Relaxed);
                        let Some(item) = items.get(index) else {
                            return done;
                        };
                        done.push((index, work(item)));
                    }
                })
            })
            .collect();
        workers
            .into_iter()
            .flat_map(|worker| match worker.join() {
                Ok(done) => done,
                Err(panic) => std::panic::resume_unwind(panic),
            })
            .collect()
    });
    results.sort_by_key(|(index, _)| *index);
    results.into_iter().map(|(_, result)| result).collect()
}

#[cfg(test)]
mod tests;
