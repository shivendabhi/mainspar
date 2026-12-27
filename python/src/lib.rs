//! The part of the Python package that is written in Rust.
//!
//! Python passes the brief as JSON and gets the results back as JSON. The dataclasses in
//! `mainspar/__init__.py` are what a user sees.

use mainspar::aero::{Aerodynamics, Grid};
use mainspar::design::{Concept, Lift, Motors, TailShape};
use mainspar::material::{Estimate, Properties};
use mainspar::mission::{Mission, Rules};
use mainspar::power::PowerModel;
use mainspar::sizing::{Avionics, Brief, Kind, Models, Requirement, SizingError};
use mainspar::structure::Style;
use mainspar::study::{Contender, Entry, Study, compare};
use mainspar::updates::MassUpdates;
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use serde::Deserialize;
use serde_json::{Value, json};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    mission: Mission,
    concepts: Vec<ConceptInput>,
    style: Style,
    avionics: Avionics,
    battery_voltage: f64,
    rules: Rules,
    starts: usize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ConceptInput {
    name: String,
    flaps: bool,
    motors: u32,
    tail: TailShape,
}

impl ConceptInput {
    fn entry(self) -> PyResult<Entry> {
        let motors = match self.motors {
            1 => Motors::One,
            2 => Motors::Two,
            other => {
                let message = format!("a concept has 1 or 2 motors, not {other}");
                return Err(PyValueError::new_err(message));
            }
        };
        let lift = if self.flaps {
            Lift::Flapped
        } else {
            Lift::Plain
        };
        Ok(Entry {
            name: self.name,
            concept: Concept {
                lift,
                motors,
                tail: self.tail,
            },
        })
    }
}

fn summary(study: &Study) -> String {
    let ranked = study.ranked.iter();
    json!({
        "winner": study.winner().map(|winner| &winner.entry.name),
        "ranked": ranked.map(|contender| summarize(study, contender)).collect::<Vec<_>>(),
        "failed": study.failed.iter().map(|failure| json!({
            "name": failure.entry.name,
            "limiting": failure.limiting.iter().map(demand).collect::<Vec<_>>(),
            "flies_with": failure.flies_with,
        })).collect::<Vec<_>>(),
    })
    .to_string()
}

fn summarize(study: &Study, contender: &Contender) -> Value {
    // The lightest concept ties when another one ties with it.
    let ties = contender.ties() && study.is_tie();
    let aircraft = &contender.aircraft;
    let wing = &aircraft.design.wing.surface;
    let masses = aircraft.masses.items.iter();
    json!({
        "name": contender.entry.name,
        "mass": estimate(&contender.mass),
        "behind": estimate(&contender.behind),
        "ties": ties,
        "wing_span": wing.span,
        "wing_area": wing.area(),
        "airspeed": aircraft.cruise.airspeed,
        "masses": masses.map(|item| (item.name.0.to_string(), item.mass)).collect::<Vec<_>>(),
        "controlling": aircraft.requirements.iter()
            .filter(|requirement| requirement.is_tight() && requirement.kind != Kind::Balance)
            .map(|requirement| requirement.name)
            .collect::<Vec<_>>(),
        "costs": contender.costs.as_ref().map(|costs| {
            costs.iter().map(|cost| (cost.name, cost.per_unit)).collect::<Vec<_>>()
        }),
    })
}

/// JSON has no infinity, so an end without a limit becomes `null`.
fn estimate(estimate: &Estimate) -> Value {
    json!([estimate.value, estimate.low, estimate.high])
}

fn demand(demand: &Requirement<f64>) -> Value {
    json!([demand.name, demand.excess])
}

#[pyfunction]
fn solve(py: Python<'_>, input: &str) -> PyResult<String> {
    let input: Input = serde_json::from_str(input).map_err(|error| {
        // The user never sees the JSON, so its lines and columns say nothing.
        let message = error.to_string();
        let message = message.split(" at line ").next().unwrap_or_default();
        PyValueError::new_err(message.to_owned())
    })?;
    let brief = Brief {
        mission: input.mission,
        rules: input.rules,
        style: input.style,
        properties: Properties::standard(),
        avionics: input.avionics,
        battery_voltage: input.battery_voltage,
        updates: MassUpdates::default(),
    };
    let entries = input
        .concepts
        .into_iter()
        .map(ConceptInput::entry)
        .collect::<PyResult<Vec<_>>>()?;
    py.detach(|| {
        let models = Models {
            aerodynamics: Aerodynamics::new(Grid::COARSE)?,
            power: PowerModel::new()?,
        };
        compare(&brief, &entries, &models, input.starts).map(|study| summary(&study))
    })
    .map_err(python_error)
}

fn python_error(error: SizingError) -> PyErr {
    match error {
        SizingError::Mission(_) => PyValueError::new_err(error.to_string()),
        _ => PyRuntimeError::new_err(error.to_string()),
    }
}

#[pymodule]
fn _native(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_function(wrap_pyfunction!(solve, module)?)
}
