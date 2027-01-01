//! The part of the Python package that is written in Rust.
//!
//! Python passes a brief as JSON and gets results back as JSON. The dataclasses in
//! `mainspar/__init__.py` are what a user sees.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock};

use mainspar::aero::{self, AeroError, Aerodynamics, Airfoil, Grid};
use mainspar::corrections::{self, BetterNumber, Corrections, Quantity};
use mainspar::design::{Concept, Lift, Motors, TailShape};
use mainspar::goal::{Flown, Goal, Range, Score};
use mainspar::mass::SourceId;
use mainspar::material::{Estimate, Properties};
use mainspar::mission::{Mission, Rules};
use mainspar::parts::{self, PartsError, SurfaceParts};
use mainspar::power::PowerModel;
use mainspar::sizing::{self, Avionics, Brief, Models, NAMES, SizingError, Unknowns};
use mainspar::steps::{self, Guesses};
use mainspar::structure::Style;
use mainspar::study::{self, Contender, Driver, Entry, Study};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::IntoPyDict;
use serde::Deserialize;
use serde::de::DeserializeOwned;
use serde_json::{Value, json};

/// Anything that ends a call early. `?` turns the errors of the library into it.
struct Stop(PyErr);

impl From<PyErr> for Stop {
    fn from(error: PyErr) -> Self {
        Self(error)
    }
}

impl From<Stop> for PyErr {
    fn from(stop: Stop) -> Self {
        stop.0
    }
}

impl From<PartsError> for Stop {
    fn from(error: PartsError) -> Self {
        match error {
            PartsError::Sizing(error) => error.into(),
            PartsError::DoesNotFit { .. }
            | PartsError::Overlap { .. }
            | PartsError::MassGiven(_)
            | PartsError::NoAircraft => Self(PyValueError::new_err(error.to_string())),
        }
    }
}

impl From<SizingError> for Stop {
    fn from(error: SizingError) -> Self {
        let message = error.to_string();
        let mut cause = &error;
        while let SizingError::NoStart(inner) = cause {
            cause = inner;
        }
        Self(match cause {
            SizingError::Brief(_)
            | SizingError::Correction(_)
            | SizingError::FixedOutOfRange { .. }
            | SizingError::NoCustomAirfoil(_)
            | SizingError::NotADesign { .. }
            | SizingError::Score => PyValueError::new_err(message),
            SizingError::Aero(_)
            | SizingError::Power(_)
            | SizingError::Property(_)
            | SizingError::NoLift
            | SizingError::NoStart(_) => PyRuntimeError::new_err(message),
        })
    }
}

/// A brief as JSON, and the formula of its score.
type Case = (String, Option<Py<PyAny>>);

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BriefInput {
    mission: Mission,
    style: Style,
    /// `None` is the generic airfoil.
    airfoil: Option<AirfoilInput>,
    avionics: Avionics,
    battery_voltage: f64,
    rules: Rules,
    fixed: Unknowns<Option<f64>>,
    /// The ranges of payload mass and distance that the score opens.
    open: [Option<Range>; 2],
    corrections: Vec<CorrectionInput>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct AirfoilInput {
    name: String,
    outline: Vec<[f64; 2]>,
    /// See [`Airfoil::with_lift_limit`].
    lift_limit: Option<Box<AirfoilInput>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CorrectionInput {
    /// What the design was sized for.
    study: BriefInput,
    concept: ConceptInput,
    design: Unknowns<Option<f64>>,
    numbers: Numbers,
}

/// Each quantity with its better value, and where the values come from.
#[derive(Deserialize)]
struct Numbers(Vec<(String, f64)>, String);

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ConceptInput {
    name: String,
    flaps: bool,
    motors: u32,
    tail: TailShape,
}

/// The first exception that a score raised. A search tries many aircraft at once, so the
/// exception waits here until all of them end.
#[derive(Clone, Default)]
struct Raised(Arc<Mutex<Option<PyErr>>>);

impl Raised {
    fn score(&self, formula: Py<PyAny>, [payload_mass, distance]: [Option<Range>; 2]) -> Goal {
        let raised = self.clone();
        let mut score = Score::new(move |flown| {
            Python::attach(|py| call(py, &formula, flown)).unwrap_or_else(|error| {
                let mut first = raised
                    .0
                    .lock()
                    .expect("no thread panics while it holds this");
                first.get_or_insert(error);
                f64::NAN
            })
        });
        score.payload_mass = payload_mass;
        score.distance = distance;
        Goal::Highest(score)
    }

    /// Runs `work` without holding up other Python threads.
    fn run(
        &self,
        py: Python<'_>,
        work: impl FnOnce(&Models) -> Result<Value, Stop> + Send,
    ) -> Result<String, Stop> {
        let result = py.detach(|| work(models()?));
        match self.0.lock().expect("every thread has ended").take() {
            Some(error) => Err(Stop(error)),
            None => result.map(|value| value.to_string()),
        }
    }
}

fn call(py: Python<'_>, formula: &Py<PyAny>, flown: &Flown) -> PyResult<f64> {
    let values = [
        ("takeoff_mass", flown.takeoff_mass),
        ("payload_mass", flown.payload_mass),
        ("distance", flown.distance),
        ("flight_time", flown.flight_time),
        ("airspeed", flown.airspeed),
        ("energy_used", flown.energy_used),
        ("stored_energy", flown.stored_energy),
        ("wing_span", flown.wing_span),
        ("wing_area", flown.wing_area),
    ];
    let values = values.into_py_dict(py)?;
    formula.call(py, (), Some(&values))?.extract(py)
}

/// Making the models takes much longer than using them.
fn models() -> Result<&'static Models, SizingError> {
    static MODELS: OnceLock<Models> = OnceLock::new();
    if let Some(models) = MODELS.get() {
        return Ok(models);
    }
    let models = Models {
        aerodynamics: Aerodynamics::new(Grid::COARSE)?,
        power: PowerModel::new()?,
    };
    Ok(MODELS.get_or_init(|| models))
}

fn parse<T: DeserializeOwned>(json: &str) -> PyResult<T> {
    serde_json::from_str(json).map_err(|error| {
        // The user never sees the JSON, so its lines and columns say nothing.
        let message = error.to_string();
        let message = message.split(" at line ").next().unwrap_or_default();
        PyValueError::new_err(message.to_owned())
    })
}

/// What most calls start with.
fn read(case: Case, concept: &str) -> PyResult<(Raised, Concept, Brief)> {
    let raised = Raised::default();
    let concept = parse::<ConceptInput>(concept)?.concept()?;
    let brief = brief(case, &raised)?;
    Ok((raised, concept, brief))
}

fn brief((json, formula): Case, raised: &Raised) -> PyResult<Brief> {
    let input: BriefInput = parse(&json)?;
    let open = input.open;
    let mut brief = input.brief()?;
    if let Some(formula) = formula {
        brief.goal = raised.score(formula, open);
    }
    Ok(brief)
}

impl BriefInput {
    fn brief(self) -> PyResult<Brief> {
        let mut corrections = Corrections::default();
        for CorrectionInput {
            study,
            concept,
            design,
            numbers,
        } in self.corrections
        {
            let design = complete(design)?;
            corrections.add(
                &study.brief()?,
                concept.concept()?,
                &design,
                numbers.better(),
            );
        }
        Ok(Brief {
            mission: self.mission,
            goal: Goal::Lightest,
            rules: self.rules,
            style: self.style,
            airfoil: match self.airfoil {
                Some(own) => Arc::new(own.airfoil()?),
                None => Airfoil::generic(),
            },
            properties: Properties::standard(),
            avionics: self.avionics,
            battery_voltage: self.battery_voltage,
            fixed: self.fixed,
            corrections,
        })
    }
}

impl AirfoilInput {
    fn airfoil(&self) -> PyResult<Airfoil> {
        let own = Airfoil::from_outline(&self.name, &self.outline).map_err(bad_outline)?;
        let Some(tested) = &self.lift_limit else {
            return Ok(own);
        };
        let limited = own.with_lift_limit(Arc::new(tested.airfoil()?));
        Ok(limited.expect("an outline gives an airfoil a shape of its own"))
    }
}

fn bad_outline(error: AeroError) -> PyErr {
    PyValueError::new_err(error.to_string())
}

impl Numbers {
    fn better(self) -> Vec<BetterNumber> {
        let Self(numbers, source) = self;
        let better = numbers.into_iter().map(|(quantity, value)| BetterNumber {
            quantity: match quantity.as_str() {
                "drag" => Quantity::Drag,
                "body drag" => Quantity::BodyDrag,
                "stall lift" => Quantity::StallLift,
                "energy" => Quantity::Energy,
                "wing bending stiffness" => Quantity::WingBending,
                "wing twist stiffness" => Quantity::WingTwist,
                "wing strength" => Quantity::WingStrength,
                _ => Quantity::Mass(quantity),
            },
            value,
            source: SourceId(source.clone()),
        });
        better.collect()
    }
}

impl ConceptInput {
    fn concept(&self) -> PyResult<Concept> {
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
        Ok(Concept {
            lift,
            motors,
            tail: self.tail,
        })
    }
}

/// A design needs a value for every unknown.
fn complete(design: Unknowns<Option<f64>>) -> PyResult<Unknowns<f64>> {
    let mut complete = Unknowns::default();
    for name in NAMES {
        complete[name] = design[name]
            .ok_or_else(|| PyValueError::new_err(format!("the design has no `{name}`")))?;
    }
    Ok(complete)
}

fn value(result: impl serde::Serialize) -> Value {
    serde_json::to_value(result).expect("results have text for keys")
}

/// JSON has no infinity, so a number without a limit becomes text that Python reads.
fn number(number: f64) -> Value {
    if number.is_finite() {
        json!(number)
    } else {
        json!(number.to_string())
    }
}

fn estimate(estimate: &Estimate) -> Value {
    [estimate.value, estimate.low, estimate.high]
        .map(number)
        .into()
}

fn contender(study: &Study, contender: &Contender) -> Value {
    let driver =
        |driver: &Driver| json!([driver.input, number(driver.at_low), number(driver.at_high)]);
    json!({
        "name": contender.entry.name,
        "aircraft": contender.aircraft,
        "merit": estimate(&contender.merit),
        "behind": estimate(&contender.behind),
        "ties": study.ties(contender),
        "drivers": contender.drivers.iter().map(driver).collect::<Vec<_>>(),
        "sensitivities": contender.sensitivities,
    })
}

/// The name and the points in a coordinate file.
#[pyfunction]
fn parse_dat(text: &str) -> PyResult<(String, Vec<[f64; 2]>)> {
    aero::parse_dat(text).map_err(bad_outline)
}

/// The camber and the thickness of an airfoil, divided by chord.
#[pyfunction]
fn proportions(name: String, outline: Vec<[f64; 2]>) -> PyResult<[f64; 2]> {
    let airfoil = Airfoil::from_outline(&name, &outline).map_err(bad_outline)?;
    Ok(airfoil.proportions().expect("an outline has proportions"))
}

/// `candidates` is a list of [`AirfoilInput`].
#[pyfunction]
fn airfoils(
    py: Python<'_>,
    case: Case,
    concept: &str,
    candidates: &str,
    starts: usize,
) -> Result<String, Stop> {
    let (raised, concept, brief) = read(case, concept)?;
    let candidates = airfoil_list(candidates)?;
    raised.run(py, |models| {
        let study = study::airfoils(&brief, concept, models, &candidates, starts)?;
        Ok(value(study))
    })
}

/// `rivals` is a list of [`AirfoilInput`].
#[pyfunction]
fn custom_airfoil(
    py: Python<'_>,
    case: Case,
    concept: &str,
    rivals: &str,
    starts: usize,
) -> Result<String, Stop> {
    let (raised, concept, brief) = read(case, concept)?;
    let rivals = airfoil_list(rivals)?;
    raised.run(py, |models| {
        let found = study::custom_airfoil(&brief, concept, models, &rivals, starts)?;
        Ok(json!({ "found": found, "outline": found.airfoil.outline() }))
    })
}

fn airfoil_list(json: &str) -> PyResult<Vec<Arc<Airfoil>>> {
    let inputs = parse::<Vec<AirfoilInput>>(json)?;
    let airfoils = inputs.iter().map(|own| own.airfoil().map(Arc::new));
    airfoils.collect()
}

#[pyfunction]
fn compare(py: Python<'_>, case: Case, concepts: &str, starts: usize) -> Result<String, Stop> {
    let raised = Raised::default();
    let brief = brief(case, &raised)?;
    let entries = parse::<Vec<ConceptInput>>(concepts)?
        .into_iter()
        .map(|input| {
            Ok(Entry {
                concept: input.concept()?,
                name: input.name,
            })
        })
        .collect::<PyResult<Vec<_>>>()?;
    raised.run(py, |models| {
        let study = study::compare(&brief, &entries, models, starts)?;
        let ranked = study.ranked.iter().map(|own| contender(&study, own));
        Ok(json!({
            "winner": study.winner().map(|winner| &winner.entry.name),
            "ranked": ranked.collect::<Vec<_>>(),
            "failed": study.failed.iter().map(|failure| json!({
                "name": failure.entry.name,
                "limiting": failure.limiting,
                "flies_with": failure.flies_with,
            })).collect::<Vec<_>>(),
        }))
    })
}

#[pyfunction]
fn sweep(py: Python<'_>, cases: Vec<Case>, concept: &str, starts: usize) -> Result<String, Stop> {
    let raised = Raised::default();
    let concept = parse::<ConceptInput>(concept)?.concept()?;
    let briefs = cases.into_iter().map(|case| brief(case, &raised));
    let briefs = briefs.collect::<PyResult<Vec<_>>>()?;
    raised.run(py, |models| {
        Ok(value(sizing::sweep(&briefs, concept, models, starts)?))
    })
}

#[pyfunction]
fn evaluate(py: Python<'_>, case: Case, concept: &str, design: &str) -> Result<String, Stop> {
    let (raised, concept, brief) = read(case, concept)?;
    let design = complete(parse(design)?)?;
    raised.run(py, |models| {
        Ok(value(sizing::evaluate(&brief, concept, models, &design)?))
    })
}

#[pyfunction]
fn sensitivities(py: Python<'_>, case: Case, concept: &str, design: &str) -> Result<String, Stop> {
    let (raised, concept, brief) = read(case, concept)?;
    let design = complete(parse(design)?)?;
    raised.run(py, |models| {
        let aircraft = sizing::evaluate(&brief, concept, models, &design)?;
        Ok(value(study::sensitivities(
            &brief, concept, models, &aircraft,
        )?))
    })
}

#[pyfunction]
fn walk(
    py: Python<'_>,
    case: Case,
    concept: &str,
    guesses: &str,
    starts: usize,
) -> Result<String, Stop> {
    let (raised, concept, brief) = read(case, concept)?;
    let guesses: Guesses = parse(guesses)?;
    raised.run(py, |models| {
        let steps = steps::walk(&brief, concept, models, &guesses, starts)?;
        Ok(json!({ "steps": steps, "gap": steps.gap() }))
    })
}

#[pyfunction]
fn build(py: Python<'_>, case: Case, concept: &str, design: &str) -> Result<String, Stop> {
    let (raised, concept, brief) = read(case, concept)?;
    let design = complete(parse(design)?)?;
    raised.run(py, |models| {
        let ideal = sizing::evaluate(&brief, concept, models, &design)?;
        let built = parts::build(&brief, concept, models, &ideal)?;
        let tail: Vec<_> = built.tail.iter().map(SurfaceParts::step).collect();
        let steps = json!({
            "aircraft": built.step(),
            "wing": built.wing.step(),
            "tail": tail,
            "body": built.body.step(),
        });
        Ok(json!({ "built": built, "steps": steps }))
    })
}

/// `numbers` takes a list of designs as JSON, and returns [`Numbers`] for each as JSON.
#[pyfunction]
fn refine(
    py: Python<'_>,
    case: Case,
    concept: &str,
    starts: usize,
    rounds: usize,
    along: Vec<String>,
    numbers: Py<PyAny>,
) -> Result<String, Stop> {
    let (raised, concept, brief) = read(case, concept)?;
    let along: Vec<&str> = along.iter().map(String::as_str).collect();
    let better = |_: &Brief, designs: &[Unknowns<f64>]| -> Result<Vec<Vec<BetterNumber>>, Stop> {
        let designs = value(designs).to_string();
        let answer: String = Python::attach(|py| numbers.call1(py, (designs,))?.extract(py))?;
        let answers = parse::<Vec<Numbers>>(&answer)?.into_iter();
        Ok(answers.map(Numbers::better).collect())
    };
    raised.run(py, |models| {
        let refined = corrections::refine(&brief, concept, models, starts, rounds, &along, better)?;
        Ok(json!({ "rounds": refined.rounds, "settled": refined.settled }))
    })
}

/// Heights of the upper and the lower side of an airfoil at fractions of the chord, divided by
/// chord.
#[pyfunction]
fn sides(
    airfoil: &str,
    camber: f64,
    thickness_ratio: f64,
    places: Vec<f64>,
) -> PyResult<Vec<[f64; 2]>> {
    let airfoil = match parse::<Option<AirfoilInput>>(airfoil)? {
        Some(own) => Arc::new(own.airfoil()?),
        None => Airfoil::generic(),
    };
    let places = places.into_iter();
    Ok(places
        .map(|x| airfoil.sides(x, camber, thickness_ratio))
        .collect())
}

/// The value of every material property, by its name.
#[pyfunction]
fn properties() -> String {
    let properties = Properties::standard();
    value(properties.values().collect::<BTreeMap<_, _>>()).to_string()
}

#[pymodule]
fn _native(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add_function(wrap_pyfunction!(properties, module)?)?;
    module.add_function(wrap_pyfunction!(sides, module)?)?;
    module.add_function(wrap_pyfunction!(parse_dat, module)?)?;
    module.add_function(wrap_pyfunction!(proportions, module)?)?;
    module.add_function(wrap_pyfunction!(airfoils, module)?)?;
    module.add_function(wrap_pyfunction!(custom_airfoil, module)?)?;
    module.add_function(wrap_pyfunction!(compare, module)?)?;
    module.add_function(wrap_pyfunction!(sweep, module)?)?;
    module.add_function(wrap_pyfunction!(evaluate, module)?)?;
    module.add_function(wrap_pyfunction!(build, module)?)?;
    module.add_function(wrap_pyfunction!(sensitivities, module)?)?;
    module.add_function(wrap_pyfunction!(walk, module)?)?;
    module.add_function(wrap_pyfunction!(refine, module)?)
}
