//! Looks for the best aircraft of a problem, from many starting points.

use std::cell::RefCell;

use crate::optimize::{Minimum, TOLERANCE, meet_constraints, minimize};
use crate::parallel::in_parallel;
use crate::sizing::problem::Problem;
use crate::sizing::requirements::{Kind, Requirement};
use crate::sizing::unknowns::{COUNT, Unknowns};
use crate::sizing::{Outcome, SizingError};

/// For one search. Most need about 40.
pub(super) const MAX_EVALUATIONS: usize = 150;

/// What the searches from every starting point found.
pub(crate) enum Found {
    /// The `x` of the best aircraft.
    Best(Vec<f64>),
    /// The demands in the way, as in [`Outcome::DoesNotClose`](crate::sizing::Outcome).
    Nothing {
        limiting: Vec<Requirement<f64>>,
        /// The `x` of the aircraft that misses them by the least.
        closest: Option<Vec<f64>>,
    },
}

impl Problem<'_> {
    pub(crate) fn size(&self, starts: usize) -> Result<Outcome, SizingError> {
        Ok(match self.search(starts)? {
            Found::Best(x) => Outcome::Solved(Box::new(self.aircraft(&x)?)),
            Found::Nothing { limiting, .. } => Outcome::DoesNotClose { limiting },
        })
    }

    pub(crate) fn search(&self, starts: usize) -> Result<Found, SizingError> {
        let points = self.starting_points(starts.max(1))?;
        let found = in_parallel(&points, |start| self.solve(start));
        match best(found.into_iter().flatten()) {
            Some(best) => Ok(Found::Best(best.x)),
            None => self.explain(&points),
        }
    }

    /// The best aircraft near the answer `x` of a slightly different problem.
    pub(crate) fn search_near(&self, x: &[f64]) -> Option<Minimum> {
        best(self.follow(x).into_iter().chain(self.solve(x)))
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
        minimize(watched, x, &self.bounds, EVALUATIONS).or_else(|| {
            let (_, near) = closest.take()?;
            let inside = meet_constraints(|x| self.values(x), &near, &self.bounds)?;
            minimize(|x| self.values(x), &inside, &self.bounds, EVALUATIONS)
        })
    }

    /// Whether an aircraft near `x` meets every demand.
    pub(crate) fn flies_near(&self, x: &[f64]) -> Result<bool, SizingError> {
        match self.closest(&[x.to_vec()]) {
            Some(closest) => Ok(self.missed_demands(&closest)?.is_empty()),
            None => Ok(false),
        }
    }

    /// Points of a Halton sequence inside the usual range of each unknown, without those
    /// where the models have no value.
    pub(crate) fn starting_points(&self, count: usize) -> Result<Vec<Vec<f64>>, SizingError> {
        /// How many points to try for each one that is needed.
        const TRIES: usize = 20;
        /// The first points of the sequence line up in large bases.
        const SKIPPED: usize = 100;
        let mut points = Vec::with_capacity(count);
        let mut failure = None;
        for index in 1..=count * TRIES {
            let point: Vec<f64> = self
                .free
                .iter()
                .map(|&place| {
                    let variable = &self.variables[place];
                    let (low, high) = variable.usual;
                    let (low, high) = (variable.scaled(low), variable.scaled(high));
                    low + (high - low) * halton(index + SKIPPED, PRIMES[place])
                })
                .collect();
            match self.aircraft(&point) {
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
    pub(crate) fn solve(&self, start: &[f64]) -> Option<Minimum> {
        let search =
            |start: &[f64]| minimize(|x| self.values(x), start, &self.bounds, MAX_EVALUATIONS);
        let index = Unknowns::from_array(std::array::from_fn(|index| index)).wing_camber;
        let Some(place) = self.free.iter().position(|&free| free == index) else {
            return search(start);
        };
        let camber = self.variables[index];
        let (little, much) = camber.usual;
        best([little, much].into_iter().filter_map(|value| {
            let mut start = start.to_vec();
            start[place] = camber.scaled(value);
            search(&start)
        }))
    }

    /// What stands in the way when no search found an aircraft.
    pub(super) fn explain(&self, points: &[Vec<f64>]) -> Result<Found, SizingError> {
        let Some(closest) = self.closest(points) else {
            return Ok(Found::Nothing {
                limiting: vec![],
                closest: None,
            });
        };
        let limiting = self.missed_demands(&closest)?;
        // This search can find an aircraft that the first one missed. It stops at any that
        // works, so look for the best from there.
        if limiting.is_empty() {
            let best = self.solve(&closest);
            return Ok(Found::Best(best.map_or(closest, |best| best.x)));
        }
        Ok(Found::Nothing {
            limiting,
            closest: Some(closest),
        })
    }

    fn missed_demands(&self, x: &[f64]) -> Result<Vec<Requirement<f64>>, SizingError> {
        let mut requirements = self.aircraft(x)?.requirements;
        requirements.retain(|r| r.kind == Kind::Demand && r.excess > TOLERANCE);
        Ok(requirements)
    }

    /// Relaxes what the mission asks for, by as little in total as gives an aircraft.
    /// What that aircraft still misses is what stands in the way.
    fn closest(&self, points: &[Vec<f64>]) -> Option<Vec<f64>> {
        const LARGEST_MISS: f64 = 1e3;
        // The places of the demands among the constraints, which are the same everywhere.
        let requirements = self.aircraft(points.first()?).ok()?.requirements;
        let demands: Vec<usize> = (0..requirements.len())
            .filter(|&index| requirements[index].kind == Kind::Demand)
            .collect();
        let (unknowns, count) = (self.free.len(), demands.len());
        let mut bounds = self.bounds.clone();
        bounds.extend(vec![(0.0, LARGEST_MISS); count]);
        // After the unknowns of the aircraft comes one miss for each demand.
        let relaxed = |x: &[f64]| {
            let (x, misses) = x.split_at(unknowns);
            let mut values = self.values(x)?;
            values.objective = misses.iter().sum();
            values.objective_gradient = [vec![0.0; unknowns], vec![1.0; count]].concat();
            for slopes in &mut values.constraint_gradients {
                slopes.extend(vec![0.0; count]);
            }
            for (place, (miss, &demand)) in misses.iter().zip(&demands).enumerate() {
                values.constraints[demand] -= miss;
                values.constraint_gradients[demand][unknowns + place] = -1.0;
            }
            Some(values)
        };
        let found = in_parallel(points, |start| {
            let values = self.values(start)?;
            let misses = demands
                .iter()
                .map(|&demand| values.constraints[demand].max(0.0));
            let start: Vec<f64> = start.iter().copied().chain(misses).collect();
            minimize(relaxed, &start, &bounds, MAX_EVALUATIONS)
        });
        best(found.into_iter().flatten()).map(|closest| closest.x[..unknowns].to_vec())
    }
}

fn best(found: impl Iterator<Item = Minimum>) -> Option<Minimum> {
    found.min_by(|a, b| a.values.objective.total_cmp(&b.values.objective))
}

const PRIMES: [usize; COUNT] = [
    2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61, 67, 71, 73, 79, 83, 89,
];

/// Point `index` of the Halton sequence, which fills the range from 0 to 1 evenly.
fn halton(mut index: usize, base: usize) -> f64 {
    let (mut value, mut digit) = (0.0, 1.0);
    while index > 0 {
        digit /= base as f64;
        value += digit * (index % base) as f64;
        index /= base;
    }
    value
}
