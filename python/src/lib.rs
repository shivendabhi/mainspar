//! The part of the Python package that is written in Rust.
//!
//! Python passes the brief as JSON and gets the results back as JSON. The dataclasses in
//! `mainspar/__init__.py` are what a user sees.

use mainspar::aero::{Aerodynamics, Grid};
use mainspar::design::{Concept, Lift, Motors, TailShape};
use mainspar::material::{Estimate, Properties};
use mainspar::mission::{Mission, Payload, Rules};
use mainspar::power::PowerModel;
use mainspar::report;
use mainspar::sizing::{Avionics, Brief, Models, Requirement, SizingError};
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
    mission: MissionInput,
    concepts: Vec<ConceptInput>,
    style: Style,
    avionics: Avionics,
    battery_voltage: f64,
    rules: Rules,
    starts: usize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MissionInput {
    payload_mass: f64,
    payload_size: [f64; 3],
    distance: f64,
    time_limit: f64,
    headwind: f64,
    stall_speed: f64,
    climb_rate: f64,
    climb_height: f64,
    battery_reserve: f64,
    altitude: f64,
    temperature: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ConceptInput {
    name: String,
    flaps: bool,
    motors: u32,
    tail: TailShape,
}

impl MissionInput {
    fn mission(&self) -> Mission {
        Mission {
            payload: Payload {
                mass: self.payload_mass,
                size: self.payload_size,
            },
            distance: self.distance,
            time_limit: self.time_limit,
            headwind: self.headwind,
            stall_speed: self.stall_speed,
            climb_rate: self.climb_rate,
            climb_height: self.climb_height,
            altitude: self.altitude,
            temperature: self.temperature,
            battery_reserve: self.battery_reserve,
        }
    }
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

#[pyclass(frozen)]
struct Solved {
    brief: Brief,
    models: Models,
    study: Study,
}

#[pymethods]
impl Solved {
    fn summary(&self) -> String {
        json!({
            "winner": self.study.winner().map(|winner| &winner.entry.name),
            "ranked": self.study.ranked.iter().map(|contender| self.contender(contender)).collect::<Vec<_>>(),
            "failed": self.study.failed.iter().map(|failure| json!({
                "name": failure.entry.name,
                "limiting": failure.limiting.iter().map(demand).collect::<Vec<_>>(),
                "flies_with": failure.flies_with,
            })).collect::<Vec<_>>(),
        })
        .to_string()
    }

    /// The study never changes, so a copy can share it.
    fn __deepcopy__(slf: Py<Self>, _memo: &Bound<'_, PyAny>) -> Py<Self> {
        slf
    }

    fn report(&self, py: Python<'_>) -> PyResult<String> {
        py.detach(|| report::html(&self.brief, &self.study, &self.models))
            .map_err(python_error)
    }
}

impl Solved {
    fn contender(&self, contender: &Contender) -> Value {
        // The lightest concept ties when another one ties with it.
        let ties = contender.ties() && self.study.is_tie();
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
                .filter(|requirement| requirement.is_tight() && !requirement.is_balance())
                .map(|requirement| requirement.name)
                .collect::<Vec<_>>(),
            "costs": contender.costs.as_ref().map(|costs| {
                costs.iter().map(|cost| (cost.name, cost.per_unit)).collect::<Vec<_>>()
            }),
        })
    }
}

/// JSON has no infinity, so an end without a limit becomes `null`.
fn estimate(estimate: &Estimate) -> Value {
    json!([estimate.value, estimate.low, estimate.high])
}

fn demand(demand: &Requirement<f64>) -> Value {
    json!([demand.name, demand.excess])
}

#[pyfunction]
fn solve(py: Python<'_>, input: &str) -> PyResult<Solved> {
    let input: Input = serde_json::from_str(input).map_err(|error| {
        // The user never sees the JSON, so its lines and columns say nothing.
        let message = error.to_string();
        let message = message.split(" at line ").next().unwrap_or_default();
        PyValueError::new_err(message.to_owned())
    })?;
    let brief = Brief {
        mission: input.mission.mission(),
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
        let study = compare(&brief, &entries, &models, input.starts)?;
        Ok(Solved {
            brief,
            models,
            study,
        })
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
    module.add_class::<Solved>()?;
    module.add_function(wrap_pyfunction!(solve, module)?)
}
