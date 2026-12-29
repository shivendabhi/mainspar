//! Compares airfoils by the best aircraft that each of them gives.

use std::sync::Arc;

use serde::Serialize;

use super::{Entry, Solved};
use crate::aero::{Airfoil, Trial};
use crate::design::Concept;
use crate::optimize::TOLERANCE;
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

/// The mean lift coefficient and Reynolds number of the wing in one part of the flight. Away from
/// the stall, the lift includes the little that the tail makes.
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

pub(super) enum Verdict {
    Flies(Box<Solved>),
    NotJudged(String),
    Fails(Vec<Requirement<f64>>),
}

/// The best aircraft with the airfoil of the brief.
///
/// A second search trusts the model everywhere. Where that finds a better aircraft that the
/// model is not sure about, the airfoil may be better than the first search says, so it is not
/// judged.
pub(super) fn judge(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    starts: usize,
) -> Result<Verdict, SizingError> {
    /// Smaller gains, as a share of the burden, do not count.
    const SMALLEST_GAIN: f64 = 0.01;
    let problem = match Problem::new(brief, concept, models) {
        // The generic airfoil comes first, so any other number is an error before this.
        Err(error @ SizingError::FixedOutOfRange { .. })
            if brief.airfoil.proportions().is_some() =>
        {
            return Ok(Verdict::NotJudged(error.to_string()));
        }
        problem => problem?,
    };
    let trust = Trial {
        lowest_confidence: 0.0,
        ..models.aerodynamics.sections().trial()
    };
    let (trusting_brief, trusting_models) = on_trial(brief, models, trust)?;
    let trusting = Problem::new(&trusting_brief, concept, &trusting_models)?;
    let solved = |x: Vec<f64>| {
        let aircraft = problem.aircraft(&x)?;
        Ok::<_, SizingError>(Box::new(Solved {
            entry: Entry {
                name: brief.airfoil.name().to_owned(),
                concept,
            },
            burden: aircraft.burden(),
            aircraft,
            x,
        }))
    };
    let look = |problem: &Problem| match problem.search(starts) {
        // Nowhere to start from, so nothing is known to be in the way.
        Err(SizingError::NoStart(_)) => Ok(Found::Nothing {
            limiting: vec![],
            closest: None,
        }),
        found => found,
    };
    let (first, second) = match look(&problem)? {
        Found::Best(x) => {
            let second = trusting.search_near(&x).map(|best| best.x);
            (Some(solved(x)?), second)
        }
        Found::Nothing { limiting, .. } => match look(&trusting)? {
            Found::Best(x) => (None, Some(x)),
            Found::Nothing { limiting: more, .. } => {
                let limiting = if limiting.is_empty() { more } else { limiting };
                return Ok(if limiting.is_empty() {
                    Verdict::NotJudged("the search found no aircraft, and not why".to_owned())
                } else {
                    Verdict::Fails(limiting)
                });
            }
        },
    };
    let better = match second {
        Some(x) => {
            let burden = trusting.aircraft(&x)?.burden();
            let known = first.as_ref().map_or(f64::INFINITY, |first| first.burden);
            (known > burden * (1.0 + SMALLEST_GAIN)).then_some(x)
        }
        None => None,
    };
    Ok(match (better, first) {
        (None, Some(first)) => Verdict::Flies(first),
        (Some(x), _) => match solved(x) {
            Ok(second) if second.aircraft.requirements.iter().all(is_met) => Verdict::Flies(second),
            Ok(_) => Verdict::NotJudged("the model is not sure about its greatest lift".to_owned()),
            Err(reason) => Verdict::NotJudged(reason.to_string()),
        },
        (None, None) => unreachable!("one of the searches found an aircraft"),
    })
}

/// As the search counts it.
fn is_met(requirement: &Requirement<f64>) -> bool {
    requirement.excess <= TOLERANCE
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
    let growth = |trial| {
        burden_on_trial(best, brief, models, trial).map(|burden| burden / best.burden - 1.0)
    };
    Ok(growth(more_drag)?.hypot(growth(less_lift)?))
}

fn tie(own: &Solved, brief: &Brief, models: &Models) -> Result<Tie, SizingError> {
    let merit = |trial| {
        let burden = burden_on_trial(own, brief, models, trial)?;
        Ok::<_, SizingError>(burden.is_finite().then(|| brief.goal.convert(burden)))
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

/// Burden when the design adapts to the trial, or infinity when no aircraft flies.
pub(super) fn burden_on_trial(
    own: &Solved,
    brief: &Brief,
    models: &Models,
    trial: Trial,
) -> Result<f64, SizingError> {
    let (brief, models) = on_trial(brief, models, trial)?;
    match own.burden_with(&brief, &models) {
        Err(SizingError::NoStart(_)) => Ok(f64::INFINITY),
        burden => burden,
    }
}

/// The better numbers of the brief stay compared with the models as they are. Otherwise a
/// correction of the drag would take the trial back out.
pub(super) fn on_trial(
    brief: &Brief,
    models: &Models,
    trial: Trial,
) -> Result<(Brief, Models), SizingError> {
    let mut brief = brief.clone();
    (brief.corrections).shift(&brief.properties, models, |_| false, |_, _| Ok(()))?;
    let models = Models {
        aerodynamics: models.aerodynamics.on_trial(trial),
        power: models.power.clone(),
    };
    Ok((brief, models))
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
