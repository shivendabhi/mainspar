//! Compares airfoils by the best aircraft that each of them gives.

use std::sync::Arc;

use serde::Serialize;

use super::{Entry, Solved};
use crate::aero::{Airfoil, Trial};
use crate::design::Concept;
use crate::parallel::try_in_parallel;
use crate::sizing::{Aircraft, Brief, Found, Models, Problem, Requirement, SizingError};

/// What each airfoil does for one concept.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct AirfoilStudy {
    /// From the best to the worst.
    pub ranked: Vec<RankedAirfoil>,
    /// The airfoils that the model is not sure about, with the reason. They may be better or
    /// worse than the others.
    pub not_judged: Vec<(Arc<Airfoil>, String)>,
    /// The airfoils without an aircraft that flies the mission, with the demands in the way.
    pub failed: Vec<(Arc<Airfoil>, Vec<Requirement<f64>>)>,
}

/// An airfoil with the best aircraft that it gives.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RankedAirfoil {
    pub airfoil: Arc<Airfoil>,
    pub aircraft: Aircraft,
    /// The takeoff mass or the score.
    pub merit: f64,
    /// How much worse `merit` is than that of the best airfoil.
    pub behind: f64,
    /// Where the wing flies, to look up in a wind tunnel test.
    pub points: Vec<WingPoint>,
    /// `None` when the airfoil is so far behind that the model is sure of it.
    pub tie: Option<Tie>,
}

/// An airfoil that may be as good as the best. It is behind by less than the errors of the
/// model are worth, so a wind tunnel test has to decide.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Tie {
    /// The merit when the wing and tail act as they do at 70% of their Reynolds number. `None`
    /// when no aircraft flies the mission then, or the model is not sure.
    pub merit_at_low_reynolds: Option<f64>,
    /// The merit when the flow over the wing and tail is turbulent from 5% of the chord, as
    /// on a rough or dirty surface.
    pub merit_when_rough: Option<f64>,
}

/// The mean lift coefficient and Reynolds number of the wing in one part of the flight.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct WingPoint {
    pub name: &'static str,
    pub lift_coefficient: f64,
    pub reynolds: f64,
}

/// Sizes the concept with each airfoil in turn, from `starts` points, and ranks the airfoils by
/// the goal of the brief. The generic airfoil is always one of them.
///
/// The order of airfoils that tie means little, and below a Reynolds number of 100,000 the
/// model does not know the order at all.
pub fn airfoils(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    candidates: &[Arc<Airfoil>],
    starts: usize,
) -> Result<AirfoilStudy, SizingError> {
    let (mut solved, mut not_judged, mut failed) = (Vec::new(), Vec::new(), Vec::new());
    let generic = Airfoil::generic();
    let others = candidates.iter().filter(|&own| *own != generic);
    for airfoil in [&generic].into_iter().chain(others) {
        let brief = Brief {
            airfoil: airfoil.clone(),
            ..brief.clone()
        };
        match judge(&brief, concept, models, starts)? {
            Verdict::Flies(own) => solved.push((brief, *own)),
            Verdict::NotJudged(reason) => not_judged.push((airfoil.clone(), reason)),
            Verdict::Fails(limiting) => failed.push((airfoil.clone(), limiting)),
        }
    }
    solved.sort_by(|(_, a), (_, b)| a.burden.total_cmp(&b.burden));
    let ranked = match solved.first() {
        Some((brief, best)) => {
            let largest_tie = best.burden * (1.0 + worth_of_errors(best, brief, models)?);
            try_in_parallel(&solved, |(brief, own)| {
                let tie = (own.burden <= largest_tie).then(|| tie(own, brief, models));
                Ok::<_, SizingError>(RankedAirfoil {
                    airfoil: brief.airfoil.clone(),
                    merit: brief.goal.convert(own.burden),
                    behind: brief.goal.gap(own.burden, best.burden),
                    points: points(&own.aircraft, brief),
                    tie: tie.transpose()?,
                    aircraft: own.aircraft.clone(),
                })
            })?
        }
        None => vec![],
    };
    Ok(AirfoilStudy {
        ranked,
        not_judged,
        failed,
    })
}

enum Verdict {
    Flies(Box<Solved>),
    NotJudged(String),
    Fails(Vec<Requirement<f64>>),
}

/// The best aircraft with the airfoil of the brief.
///
/// A second search trusts the model everywhere. Where that finds a better aircraft that the
/// model is not sure about, the airfoil may be better than the first search says, so it is not
/// judged.
fn judge(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
) -> Result<Verdict, SizingError> {
    /// Smaller gains, as a share of the burden, do not count.
    const SMALLEST_GAIN: f64 = 0.01;
    let trusting = on_trial(
        models,
        Trial {
            lowest_confidence: 0.0,
            ..Trial::default()
        },
    );
    let problem = match Problem::new(brief, concept, models) {
        // The generic airfoil comes first, so any other number is an error before this.
        Err(error @ SizingError::FixedOutOfRange { .. })
            if brief.airfoil.proportions().is_some() =>
        {
            return Ok(Verdict::NotJudged(error.to_string()));
        }
        problem => problem?,
    };
    let trusting = Problem::new(brief, concept, &trusting)?;
    let solved = |x: Vec<f64>| {
        let aircraft = problem.aircraft(&x)?;
        Ok::<_, SizingError>(Solved {
            entry: Entry {
                name: brief.airfoil.name().to_owned(),
                concept,
            },
            burden: aircraft.burden(),
            aircraft,
            x,
        })
    };
    let (first, second) = match problem.search(starts) {
        Ok(Found::Best(x)) => {
            let second = trusting.search_near(&x).map(|best| best.x);
            (Ok(solved(x)?), second)
        }
        first @ (Ok(Found::Nothing { .. }) | Err(SizingError::NoStart(_))) => {
            let second = match trusting.search(starts) {
                Ok(Found::Best(x)) => Some(x),
                Ok(Found::Nothing { .. }) => None,
                Err(SizingError::NoStart(reason)) => {
                    return Ok(Verdict::NotJudged(reason.to_string()));
                }
                Err(error) => return Err(error),
            };
            let limiting = match first {
                Ok(Found::Nothing { limiting, .. }) => limiting,
                _ => vec![],
            };
            (Err(limiting), second)
        }
        Err(error) => return Err(error),
    };
    let Some(x) = second else {
        return Ok(match first {
            Ok(first) => Verdict::Flies(Box::new(first)),
            Err(limiting) => Verdict::Fails(limiting),
        });
    };
    let burden = trusting.aircraft(&x)?.burden();
    Ok(match (first, solved(x)) {
        (Ok(first), _) if first.burden <= burden * (1.0 + SMALLEST_GAIN) => {
            Verdict::Flies(Box::new(first))
        }
        (_, Ok(second)) => Verdict::Flies(Box::new(second)),
        (_, Err(reason)) => Verdict::NotJudged(reason.to_string()),
    })
}

/// What an error of 10% in the drag of the airfoil and one of 10% in its greatest lift are worth
/// together, as a share of the burden.
fn worth_of_errors(best: &Solved, brief: &Brief, models: &Models) -> Result<f64, SizingError> {
    let more_drag = Trial {
        drag: 1.1,
        ..Trial::default()
    };
    let less_lift = Trial {
        max_lift: 0.9,
        ..Trial::default()
    };
    let [drag, lift] =
        [more_drag, less_lift].map(|trial| best.burden_with(brief, &on_trial(models, trial)));
    Ok((drag? / best.burden - 1.0).hypot(lift? / best.burden - 1.0))
}

fn tie(own: &Solved, brief: &Brief, models: &Models) -> Result<Tie, SizingError> {
    let merit = |trial| match own.burden_with(brief, &on_trial(models, trial)) {
        Ok(burden) if burden.is_finite() => Ok(Some(brief.goal.convert(burden))),
        Ok(_) | Err(SizingError::NoStart(_)) => Ok(None),
        Err(error) => Err(error),
    };
    Ok(Tie {
        merit_at_low_reynolds: merit(Trial {
            reynolds: 0.7,
            ..Trial::default()
        })?,
        merit_when_rough: merit(Trial {
            turbulent_from: 0.05,
            ..Trial::default()
        })?,
    })
}

fn on_trial(models: &Models, trial: Trial) -> Models {
    Models {
        aerodynamics: models.aerodynamics.on_trial(trial),
        power: models.power.clone(),
    }
}

/// The climb has the airspeed and the lift of the cruise.
fn points(aircraft: &Aircraft, brief: &Brief) -> Vec<WingPoint> {
    let wing = &aircraft.design.wing.surface;
    let air = brief.mission.air();
    let point = |name, airspeed: f64, lift: f64| WingPoint {
        name,
        lift_coefficient: lift / (0.5 * air.density * airspeed * airspeed * wing.area()),
        reynolds: air.density * airspeed * wing.mean_chord() / air.viscosity,
    };
    let (performance, cruise) = (&aircraft.performance, aircraft.cruise.airspeed);
    vec![
        point("cruise and climb", cruise, performance.lift),
        point(
            "stall",
            brief.mission.stall_speed,
            performance.stall.wing.lift,
        ),
        point(
            "highest airspeed",
            cruise * brief.rules.speed_margin,
            performance.lift,
        ),
    ]
}
