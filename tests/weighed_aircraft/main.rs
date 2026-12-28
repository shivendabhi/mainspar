//! Holds the calculated masses of published aircraft still, and works out the ranges of
//! the weight model from the parts that were weighed.
//!
//! `UPDATE_PREDICTIONS=1 cargo test --test weighed_aircraft` rewrites `predictions.txt`.

mod calibration;
mod prediction;
mod record;

use std::fmt::Write;

use mainspar::material::{Bound, Properties};

use crate::prediction::Part;

const FROZEN: &str = include_str!("predictions.txt");
const FROZEN_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/tests/weighed_aircraft/predictions.txt"
);

/// The predicted mass of each component, and the total with its range, in grams.
fn predictions() -> String {
    let components = [
        ("wing", Part::Wing),
        ("tail", Part::Tail),
        ("body", Part::Body),
        ("boom", Part::Boom),
        ("landing gear", Part::LandingGear),
    ];
    let mut text = String::new();
    for (name, airframe) in record::airframes() {
        let (list, total) = prediction::predict(&airframe);
        writeln!(text, "{name}").unwrap();
        for (component, part) in components {
            let mass = part.mass(&list);
            // An aircraft without a boom or a landing gear has no such line.
            if mass > 0.0 {
                writeln!(text, "  {component:32}{:8.1}", mass * 1e3).unwrap();
            }
        }
        writeln!(
            text,
            "  {:32}{:8.1}  range {:.1} to {:.1}\n",
            "TOTAL",
            total.value * 1e3,
            total.low * 1e3,
            total.high * 1e3
        )
        .unwrap();
    }
    text
}

#[test]
fn predictions_match_the_file() {
    let predictions = predictions();
    if std::env::var_os("UPDATE_PREDICTIONS").is_some() {
        std::fs::write(FROZEN_PATH, predictions).unwrap();
        return;
    }
    let frozen = FROZEN.replace("\r\n", "\n");
    for (line, (now, then)) in predictions.lines().zip(frozen.lines()).enumerate() {
        assert_eq!(now, then, "line {}", line + 1);
    }
    assert_eq!(predictions.lines().count(), frozen.lines().count());
}

#[test]
fn ranges_match_the_weighed_parts() {
    let standard = Properties::standard();
    let mut wrong = String::new();
    for calibration::Fit {
        property,
        estimate,
        samples,
    } in calibration::fits()
    {
        let at = |bound| {
            standard
                .shifted(property, bound, 1.0)
                .unwrap()
                .get(property)
        };
        let written = [
            (standard.get(property), estimate.value),
            (at(Bound::Low), estimate.low),
            (at(Bound::High), estimate.high),
        ];
        let close = |(written, fitted): (Result<f64, _>, f64)| {
            (written.unwrap() / fitted - 1.0_f64).abs() < 0.01
        };
        if !written.into_iter().all(close) {
            writeln!(wrong, "{property} should be {estimate:.4?}").unwrap();
            for (aircraft, value) in samples {
                writeln!(wrong, "    {aircraft:24} {value:.3}").unwrap();
            }
        }
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}
