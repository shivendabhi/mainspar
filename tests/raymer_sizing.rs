//! Solves a published sizing example with the optimizer that sizes aircraft.
//!
//! The example is the antisubmarine aircraft of Raymer, Aircraft Design, section 3.6,
//! with the inputs and table in the Virginia Tech course AOE 4065, "Initial Sizing:
//! Takeoff Weight Estimation", slides 63 to 66. Weights are in pounds.
//!
//! The course tries takeoff weights by hand and stops at 56,700.

use mainspar::optimize::{Values, minimize};
use nalgebra::SVector;
use num_dual::{DualNum, gradient};

const FIXED_WEIGHT: f64 = 10_800.0;

/// Fuel divided by takeoff weight, with 6% for reserves and trapped fuel.
fn fuel_fraction() -> f64 {
    let cruise = f64::exp(-9_114_000.0 * (0.5 / 3600.0) / (596.9 * 13.9));
    let loiter = |seconds: f64| f64::exp(-seconds * (0.4 / 3600.0) / 16.0);
    // Warmup and takeoff, climb, cruise, loiter, cruise, loiter, and landing.
    let landed = 0.97 * 0.985 * cruise * loiter(10_800.0) * cruise * loiter(1_200.0) * 0.995;
    1.06 * (1.0 - landed)
}

/// Empty weight that aircraft of this kind have.
fn empty_weight<D: DualNum<Primitive = f64> + Copy>(takeoff_weight: D) -> D {
    takeoff_weight.powf(0.93) * 0.93
}

#[test]
fn takeoff_weight_matches_the_worked_example() {
    let fuel = fuel_fraction();
    assert!((fuel - 0.3773).abs() < 1e-3, "{fuel}");

    // The unknown is the logarithm of the takeoff weight.
    let evaluate = |x: &[f64]| {
        let (excess, slope) = gradient(
            |x: SVector<_, 1>| {
                let weight = x[0].exp();
                let needed = weight * 0.3773 + empty_weight(weight) + FIXED_WEIGHT;
                needed / weight - 1.0
            },
            &SVector::from([x[0]]),
        );
        Some(Values {
            objective: x[0],
            objective_gradient: vec![1.0],
            constraints: vec![excess],
            constraint_gradients: vec![vec![slope[0]]],
        })
    };
    let bounds = [(1e4_f64.ln(), 1e6_f64.ln())];
    let (best, _) = minimize(evaluate, &[5e4_f64.ln()], &bounds, 100);
    let takeoff_weight = best.unwrap().x[0].exp();
    println!("takeoff weight {takeoff_weight:.0} lb");
    // The table steps by 100 at its end, and prints empty weights to 1.
    assert!((takeoff_weight - 56_700.0).abs() < 50.0);
    assert!((empty_weight(56_700.0_f64) - 24_508.0).abs() < 1.0);
    assert!((empty_weight(50_000.0_f64) - 21_803.0).abs() < 1.0);
}
