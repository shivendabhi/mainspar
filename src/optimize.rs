//! Finds the smallest value of a function under constraints, with `slsqp`.

use std::cell::RefCell;

use nalgebra::{DMatrix, DVector};

/// A constraint counts as met below this value.
pub(crate) const TOLERANCE: f64 = 1e-7;
/// Stands in for the value of a point that has none. It is far worse than any real
/// point, so the line search steps back from it.
const NO_VALUE: f64 = 1e3;

/// A function to minimize and its constraints at one point. Scale both so that a
/// change of 1 is large.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Values {
    pub(crate) objective: f64,
    pub(crate) objective_gradient: Vec<f64>,
    /// Each constraint is met when it is zero or less.
    pub(crate) constraints: Vec<f64>,
    pub(crate) constraint_gradients: Vec<Vec<f64>>,
}

impl Values {
    /// Infinite when a constraint is not a number.
    pub(crate) fn worst_violation(&self) -> f64 {
        let violations = self.constraints.iter();
        violations.fold(0.0, |worst: f64, &value| {
            worst.max(if value.is_nan() { f64::INFINITY } else { value })
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Minimum {
    pub(crate) x: Vec<f64>,
    pub(crate) values: Values,
}

/// The best point that meets every constraint, or `None` when the search finds none.
///
/// `evaluate` gives `None` where the function has no value.
pub(crate) fn minimize(
    evaluate: impl Fn(&[f64]) -> Option<Values>,
    start: &[f64],
    bounds: &[(f64, f64)],
    max_evaluations: usize,
) -> Option<Minimum> {
    let first = evaluate(start)?;
    let constraint_count = first.constraints.len();
    let cache = Cache {
        evaluate,
        latest: RefCell::new((start.to_vec(), Some(first))),
        best: RefCell::new(None),
    };
    cache.keep_best();

    let objective = |x: &[f64], gradient: Option<&mut [f64]>, (): &mut ()| {
        cache.value(x, gradient, |values| {
            (values.objective, &values.objective_gradient)
        })
    };
    let constraints: Vec<_> = (0..constraint_count)
        .map(|index| {
            let cache = &cache;
            move |x: &[f64], gradient: Option<&mut [f64]>, (): &mut ()| {
                let value = cache.value(x, gradient, |values| {
                    (
                        values.constraints[index],
                        &values.constraint_gradients[index],
                    )
                });
                // `slsqp` has no tolerance of its own, and only stops at a point
                // that meets every constraint.
                if value > 0.0 && value < TOLERANCE {
                    0.0
                } else {
                    value
                }
            }
        })
        .collect();
    let stop = slsqp::StopTols {
        ftol_rel: 1e-9,
        ..slsqp::StopTols::default()
    };
    // The best point is kept here, because a search that ends early may still have
    // found one.
    let _ = slsqp::minimize(
        objective,
        start,
        bounds,
        &constraints,
        (),
        max_evaluations,
        Some(stop),
    );
    cache.best.take()
}

/// How fast the smallest objective rises when each constraint becomes harder to meet,
/// at a minimum `x` inside `bounds`. These are the Lagrange multipliers.
///
/// They balance the slope of the objective against the slopes of the constraints and
/// bounds that hold the minimum back. `None` means that they do not balance, so `x` is
/// not a smooth minimum.
pub(crate) fn multipliers(values: &Values, x: &[f64], bounds: &[(f64, f64)]) -> Option<Vec<f64>> {
    const ACTIVE: f64 = 1e-5;
    const LARGEST_REMAINDER: f64 = 1e-3;
    let axis = |index: usize, sign: f64| {
        let mut slopes = vec![0.0; x.len()];
        slopes[index] = sign;
        slopes
    };
    let holding: Vec<usize> = (0..values.constraints.len())
        .filter(|&index| values.constraints[index] > -ACTIVE)
        .collect();
    let mut columns: Vec<Vec<f64>> = holding
        .iter()
        .map(|&index| values.constraint_gradients[index].clone())
        .collect();
    for (index, (x, (low, high))) in x.iter().zip(bounds).enumerate() {
        if x - low < ACTIVE {
            columns.push(axis(index, -1.0));
        }
        if high - x < ACTIVE {
            columns.push(axis(index, 1.0));
        }
    }
    let slopes = DMatrix::from_fn(x.len(), columns.len(), |row, column| columns[column][row]);
    let downhill = -DVector::from_column_slice(&values.objective_gradient);
    let weights = least_squares_above_zero(&slopes, &downhill)?;
    let remainder = (&slopes * &weights - &downhill).norm();
    if remainder > LARGEST_REMAINDER * downhill.norm() {
        return None;
    }
    let mut multipliers = vec![0.0; values.constraints.len()];
    for (&index, weight) in holding.iter().zip(weights.iter()) {
        multipliers[index] = *weight;
    }
    Some(multipliers)
}

/// A point near `x` that meets every constraint, or `None` when a few steps do not reach
/// one. Each step is the shortest that meets the constraints if they were straight.
pub(crate) fn meet_constraints(
    evaluate: impl Fn(&[f64]) -> Option<Values>,
    x: &[f64],
    bounds: &[(f64, f64)],
) -> Option<Vec<f64>> {
    const STEPS: usize = 6;
    const SMALL: f64 = 1e-10;
    /// Constraints this close to their limit stay on it.
    const ACTIVE: f64 = 1e-6;
    let mut x = x.to_vec();
    for _ in 0..STEPS {
        let values = evaluate(&x)?;
        if values.worst_violation() < TOLERANCE {
            return Some(x);
        }
        let held: Vec<usize> = (0..values.constraints.len())
            .filter(|&index| values.constraints[index] > -ACTIVE)
            .collect();
        // Dimensions at the edge of their range stay there.
        let slopes = DMatrix::from_fn(held.len(), x.len(), |row, column| {
            let (low, high) = bounds[column];
            if x[column] <= low || x[column] >= high {
                0.0
            } else {
                values.constraint_gradients[held[row]][column]
            }
        });
        let excess = DVector::from_fn(held.len(), |row, _| values.constraints[held[row]]);
        let step = slopes.svd(true, true).solve(&excess, SMALL).ok()?;
        for ((x, step), (low, high)) in x.iter_mut().zip(step.iter()).zip(bounds) {
            *x = (*x - step).clamp(*low, *high);
        }
    }
    None
}

/// The `x` of zero or more that brings `a * x` closest to `b`, by the method of Lawson
/// and Hanson, *Solving Least Squares Problems* (1974), chapter 23.
fn least_squares_above_zero(a: &DMatrix<f64>, b: &DVector<f64>) -> Option<DVector<f64>> {
    const STEPS: usize = 200;
    const SMALL: f64 = 1e-10;
    let mut x = DVector::zeros(a.ncols());
    let mut free: Vec<usize> = Vec::new();
    for _ in 0..STEPS {
        let gain = a.transpose() * (b - a * &x);
        let next = (0..a.ncols())
            .filter(|index| !free.contains(index) && gain[*index] > SMALL)
            .max_by(|&i, &j| gain[i].total_cmp(&gain[j]));
        let Some(next) = next else {
            return Some(x);
        };
        free.push(next);
        loop {
            let part = a
                .select_columns(&free)
                .svd(true, true)
                .solve(b, SMALL)
                .ok()?;
            // Move towards the solution of the free part until one of them reaches zero.
            let step = free
                .iter()
                .zip(part.iter())
                .filter(|(_, target)| **target <= 0.0)
                .map(|(&index, target)| x[index] / (x[index] - target))
                .fold(1.0, f64::min);
            for (&index, target) in free.iter().zip(part.iter()) {
                x[index] += step * (target - x[index]);
            }
            if step == 1.0 {
                break;
            }
            free.retain(|&index| x[index] > SMALL);
            for index in 0..x.len() {
                if !free.contains(&index) {
                    x[index] = 0.0;
                }
            }
        }
    }
    None
}

/// The callbacks of `slsqp` ask for the objective and each constraint one at a time,
/// while one evaluation gives them all. So they read from the last evaluation, and every
/// new one is compared with the best point so far.
struct Cache<F> {
    evaluate: F,
    /// The last point, with `None` where it has no value.
    latest: RefCell<(Vec<f64>, Option<Values>)>,
    best: RefCell<Option<Minimum>>,
}

impl<F: Fn(&[f64]) -> Option<Values>> Cache<F> {
    /// One function of the values at `x`, as `slsqp` wants it.
    fn value(
        &self,
        x: &[f64],
        gradient: Option<&mut [f64]>,
        pick: impl Fn(&Values) -> (f64, &Vec<f64>),
    ) -> f64 {
        if self.latest.borrow().0 != x {
            *self.latest.borrow_mut() = (x.to_vec(), (self.evaluate)(x));
            self.keep_best();
        }
        match &self.latest.borrow().1 {
            Some(values) => {
                let (value, slopes) = pick(values);
                if let Some(gradient) = gradient {
                    gradient.copy_from_slice(slopes);
                }
                value
            }
            None => {
                if let Some(gradient) = gradient {
                    gradient.fill(0.0);
                }
                NO_VALUE
            }
        }
    }

    fn keep_best(&self) {
        let latest = self.latest.borrow();
        let (x, Some(values)) = &*latest else {
            return;
        };
        let mut best = self.best.borrow_mut();
        let better = best
            .as_ref()
            .is_none_or(|best| values.objective < best.values.objective);
        if better && values.worst_violation() <= TOLERANCE {
            *best = Some(Minimum {
                x: x.clone(),
                values: values.clone(),
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Rosenbrock function inside a disc of radius 1. The published minimum is
    /// 0.0456748 at (0.786415, 0.617698).
    fn rosenbrock(x: &[f64]) -> Values {
        let (a, b) = (1.0 - x[0], x[1] - x[0] * x[0]);
        Values {
            objective: a * a + 100.0 * b * b,
            objective_gradient: vec![-2.0 * a - 400.0 * x[0] * b, 200.0 * b],
            constraints: vec![x[0] * x[0] + x[1] * x[1] - 1.0],
            constraint_gradients: vec![vec![2.0 * x[0], 2.0 * x[1]]],
        }
    }

    const BOUNDS: [(f64, f64); 2] = [(-1.5, 1.5), (-1.5, 1.5)];

    #[test]
    fn finds_a_published_minimum() {
        let best = minimize(|x| Some(rosenbrock(x)), &[-1.0, 1.0], &BOUNDS, 200).unwrap();
        assert!((best.values.objective - 0.0456748).abs() < 1e-6);
        assert!((best.x[0] - 0.786415).abs() < 1e-4);
        assert!((best.x[1] - 0.617698).abs() < 1e-4);
    }

    /// Moving the edge of the disc outwards lowers the minimum as fast as the
    /// multiplier says.
    #[test]
    fn multipliers_match_a_moved_constraint() {
        let lowest = |room: f64| {
            let moved = |x: &[f64]| {
                let mut values = rosenbrock(x);
                values.constraints[0] -= room;
                Some(values)
            };
            minimize(moved, &[-1.0, 1.0], &BOUNDS, 200).unwrap()
        };
        let best = lowest(0.0);
        let multipliers = multipliers(&best.values, &best.x, &BOUNDS).unwrap();
        let slope = (lowest(-1e-3).values.objective - lowest(1e-3).values.objective) / 2e-3;
        assert!((multipliers[0] / slope - 1.0).abs() < 1e-3);
    }

    #[test]
    fn steps_back_from_points_without_a_value() {
        let with_a_gap = |x: &[f64]| (x[1] < 0.9).then(|| rosenbrock(x));
        let best = minimize(with_a_gap, &[-0.5, 0.8], &BOUNDS, 200).unwrap();
        assert!((best.values.objective - 0.0456748).abs() < 1e-6);
    }

    #[test]
    fn reports_that_no_point_meets_the_constraints() {
        let impossible = |x: &[f64]| {
            let mut values = rosenbrock(x);
            values.constraints[0] += 2.0;
            Some(values)
        };
        assert_eq!(minimize(impossible, &[0.1, 0.1], &BOUNDS, 200), None);
    }

    #[test]
    fn meets_a_curved_constraint_within_bounds() {
        // Outside a circle of radius 1, with x[1] at the edge of its range.
        let circle = |x: &[f64]| {
            Some(Values {
                objective: 0.0,
                objective_gradient: vec![0.0; 2],
                constraints: vec![1.0 - x[0] * x[0] - x[1] * x[1]],
                constraint_gradients: vec![vec![-2.0 * x[0], -2.0 * x[1]]],
            })
        };
        let x = meet_constraints(circle, &[0.7, 0.6], &[(0.0, 2.0), (0.0, 0.6)]).unwrap();
        assert!((0.8..0.81).contains(&x[0]) && x[1] == 0.6, "{x:?}");
    }
}
