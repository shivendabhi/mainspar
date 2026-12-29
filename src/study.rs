//! Sizes several concepts for one mission, and ranks them.
//!
//! The concepts share most of their uncertainty. A battery that holds less energy makes all
//! of them heavier. So each uncertain input moves in every concept at once, and only the
//! change in the *difference* between two concepts counts towards the uncertainty of
//! their order.
//!
//! Some of it is not shared. Two airfoils differ from the model by different amounts, and
//! so do two propellers. Such an input moves alone in the concepts that have the same part.

mod airfoils;
mod custom;
mod sensitivity;
mod uncertainty;

use crate::design::Concept;
use crate::goal::Goal;
use crate::material::{Bound, Estimate, Spread};
use crate::parallel::try_in_parallel;
use crate::sizing::{Aircraft, Brief, Found, Models, Problem, Requirement, SizingError};
use uncertainty::Input;

pub use airfoils::{AirfoilStudy, RankedAirfoil, Tie, WingPoint, airfoils};
pub use custom::{CustomAirfoil, custom_airfoil};
pub use sensitivity::{Sensitivity, sensitivities};

/// One concept to compare, with the name that the results use.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub name: String,
    pub concept: Concept,
}

/// The concepts that fly the mission, and those that do not.
#[derive(Debug, Clone, PartialEq)]
pub struct Study {
    /// From the best to the worst.
    pub ranked: Vec<Contender>,
    pub failed: Vec<Failure>,
}

impl Study {
    /// The best concept, unless another one ties with it, or one that failed may fly
    /// after all.
    pub fn winner(&self) -> Option<&Contender> {
        let certain = !self.is_tie() && self.failed.iter().all(Failure::is_certain);
        self.ranked.first().filter(|_| certain)
    }

    /// Whether another concept may be as good as the best.
    pub fn is_tie(&self) -> bool {
        self.ranked
            .iter()
            .skip(1)
            .any(|contender| contender.is_near_best)
    }

    /// Whether this concept ties for the first place. The best one does when another ties
    /// with it.
    pub fn ties(&self, contender: &Contender) -> bool {
        self.is_tie() && contender.is_near_best
    }
}

/// The low end of a lead must be above this share of the lowest burden, or it does not
/// count. The ranges hold only errors that someone listed. For two concepts that are nearly
/// alike those cancel, and the range shrinks to a few grams. An assumption.
const SMALLEST_LEAD: f64 = 0.01;

/// A concept that flies the mission.
#[derive(Debug, Clone, PartialEq)]
pub struct Contender {
    pub entry: Entry,
    pub aircraft: Aircraft,
    /// The takeoff mass or the score, whichever the [`Goal`] asks for,
    /// with its 90% range. When the concept may not be able to fly the mission, the high end
    /// of the mass is infinite, or the low end of the score is zero.
    pub merit: Estimate,
    /// How much worse `merit` is than that of the best concept, with its 90% range.
    pub behind: Estimate,
    /// What moves `behind`, from the largest change to the smallest.
    pub drivers: Vec<Driver>,
    /// How much `merit` changes with each number that went in, as [`sensitivities`] gives it.
    pub sensitivities: Option<Vec<Sensitivity>>,
    /// Whether the concept may be as good as the best, or so close that the difference means
    /// nothing.
    is_near_best: bool,
}

/// A concept that does not fly the mission, with every input at its best estimate.
#[derive(Debug, Clone, PartialEq)]
pub struct Failure {
    pub entry: Entry,
    /// The demands in the way, as in [`crate::sizing::Outcome::DoesNotClose`].
    pub limiting: Vec<Requirement<f64>>,
    /// The inputs that let it fly, each alone at the end of its range that is named.
    pub flies_with: Vec<String>,
}

impl Failure {
    /// Whether the concept stays out of the study when any one input moves in its range.
    /// It is not certain when the search found nothing at all, not even what is in the way.
    pub fn is_certain(&self) -> bool {
        self.flies_with.is_empty() && !self.limiting.is_empty()
    }
}

/// The change of [`Contender::behind`] with one uncertain input at each end of its range.
#[derive(Debug, Clone, PartialEq)]
pub struct Driver {
    /// The property, and the concepts that it moved in if not in all.
    pub input: String,
    /// In units of the merit, as is `at_high`.
    pub at_low: f64,
    pub at_high: f64,
}

impl Driver {
    fn size(&self) -> f64 {
        self.at_low.abs().max(self.at_high.abs())
    }
}

/// Sizes every entry from `starts` points, and ranks them by the goal of the brief. More starts
/// take longer, and are less likely to miss the best aircraft. The examples use 16.
pub fn compare(
    brief: &Brief,
    entries: &[Entry],
    models: &Models,
    starts: usize,
) -> Result<Study, SizingError> {
    let mut solved = Vec::new();
    let mut failed = Vec::new();
    for entry in entries {
        let problem = Problem::new(brief, entry.concept, models)?;
        match problem.search(starts)? {
            Found::Best(x) => {
                solved.push((entry, Solved::new(&problem, entry.concept, x)?));
            }
            Found::Nothing { limiting, closest } => failed.push(Failure {
                entry: entry.clone(),
                limiting,
                flies_with: match closest {
                    Some(x) => flies_with(entry.concept, &x, brief, models)?,
                    None => vec![],
                },
            }),
        }
    }
    solved.sort_by(|(_, a), (_, b)| a.burden.total_cmp(&b.burden));
    Ok(Study {
        ranked: rank(&solved, brief, models)?,
        failed,
    })
}

/// Works out the ranges and the sensitivities of `solved`, which starts with the best.
fn rank(
    solved: &[(&Entry, Solved)],
    brief: &Brief,
    models: &Models,
) -> Result<Vec<Contender>, SizingError> {
    if solved.is_empty() {
        return Ok(vec![]);
    }
    let concepts: Vec<Concept> = solved.iter().map(|(entry, _)| entry.concept).collect();
    let inputs = Input::all(brief, models, &concepts);
    let pairs: Vec<_> = solved
        .iter()
        .flat_map(|(_, solved)| inputs.iter().map(move |input| (solved, input)))
        .collect();
    let changes = try_in_parallel(&pairs, |(solved, input)| {
        solved.changes(input, brief, models)
    })?;
    let moved: Vec<_> = solved
        .iter()
        .zip(changes.chunks(inputs.len()))
        .map(|((entry, solved), changes)| (*entry, Moved { solved, changes }))
        .collect();
    let (_, best) = &moved[0];
    try_in_parallel(&moved, |(entry, own)| {
        own.against(best, entry, &inputs, brief, models)
    })
}

/// The inputs that let a concept fly when each moves alone. `closest` holds the unknowns of
/// the aircraft that comes closest with every input at its best estimate.
fn flies_with(
    concept: Concept,
    closest: &[f64],
    brief: &Brief,
    models: &Models,
) -> Result<Vec<String>, SizingError> {
    let inputs = Input::all(brief, models, &[concept]);
    let ends: Vec<_> = inputs
        .iter()
        .flat_map(|input| BOUNDS.map(|bound| (input, bound)))
        .collect();
    let flies = try_in_parallel(&ends, |(input, bound)| {
        match input.at(*bound, concept, closest, brief, models)? {
            Some((brief, models)) => Problem::new(&brief, concept, &models)?.flies_near(closest),
            None => Ok(false),
        }
    })?;
    Ok(ends
        .into_iter()
        .zip(flies)
        .filter(|(_, flies)| *flies)
        .map(|((input, bound), _)| input.label_at(bound))
        .collect())
}

const BOUNDS: [Bound; 2] = [Bound::Low, Bound::High];
/// One value for an input at each of [`BOUNDS`].
type Ends = [f64; 2];

/// The best aircraft of one concept, with every input at its best estimate.
struct Solved {
    concept: Concept,
    aircraft: Aircraft,
    /// Its logarithm is [`Goal::log_burden`].
    burden: f64,
    /// The scaled unknowns.
    x: Vec<f64>,
}

impl Solved {
    fn new(problem: &Problem, concept: Concept, x: Vec<f64>) -> Result<Self, SizingError> {
        let aircraft = problem.aircraft(&x)?;
        Ok(Self {
            concept,
            burden: aircraft.burden(),
            aircraft,
            x,
        })
    }

    fn changes(&self, input: &Input, brief: &Brief, models: &Models) -> Result<Ends, SizingError> {
        let [at_low, at_high] = BOUNDS.map(|bound| self.change(input, bound, brief, models));
        Ok([at_low?, at_high?])
    }

    /// Change of the burden when the design adapts to an input at one end of its
    /// range. It is infinite when no aircraft of the concept flies the mission any more.
    fn change(
        &self,
        input: &Input,
        bound: Bound,
        brief: &Brief,
        models: &Models,
    ) -> Result<f64, SizingError> {
        match input.at(bound, self.concept, &self.x, brief, models)? {
            Some((brief, models)) => Ok(self.burden_with(&brief, &models)? - self.burden),
            None => Ok(0.0),
        }
    }

    /// Burden when the design adapts to another brief and other models.
    fn burden_with(&self, brief: &Brief, models: &Models) -> Result<f64, SizingError> {
        /// For the few cases where the search from the known answer fails.
        const STARTS: usize = 4;
        let problem = Problem::new(brief, self.concept, models)?;
        let x = match problem.search_near(&self.x) {
            Some(best) => best.x,
            None => match problem.search(STARTS)? {
                Found::Best(x) => x,
                Found::Nothing { .. } => return Ok(f64::INFINITY),
            },
        };
        Ok(problem.aircraft(&x)?.burden())
    }
}

/// A concept, and how much its burden changes with each input.
struct Moved<'a> {
    solved: &'a Solved,
    changes: &'a [Ends],
}

impl Moved<'_> {
    fn against(
        &self,
        best: &Moved,
        entry: &Entry,
        inputs: &[Input],
        brief: &Brief,
        models: &Models,
    ) -> Result<Contender, SizingError> {
        let (goal, burden) = (&brief.goal, self.solved.burden);
        let growths = self.growths().map(|ends| ends.map(f64::ln));
        let relative_growths = self
            .growths()
            .zip(best.growths())
            .map(|(own, other)| [relative(own[0], other[0]), relative(own[1], other[1])]);
        let lead = spread(relative_growths, burden);
        let least = best.solved.burden;
        Ok(Contender {
            entry: entry.clone(),
            aircraft: self.solved.aircraft.clone(),
            merit: goal.merit_of(Estimate {
                low: self.low_burden(inputs, brief, models)?,
                ..spread(growths, burden)
            }),
            behind: behind(goal, least, lead),
            drivers: self.drivers(best, inputs, goal),
            sensitivities: sensitivities(brief, entry.concept, models, &self.solved.aircraft)?,
            is_near_best: lead.low - least < SMALLEST_LEAD * least,
        })
    }

    /// What moves this concept against the best one.
    fn drivers(&self, best: &Moved, inputs: &[Input], goal: &Goal) -> Vec<Driver> {
        /// Smaller changes, as a share of the merit, come from rounding.
        const SMALLEST: f64 = 1e-9;
        let (own, least) = (self.solved.burden, best.solved.burden);
        let nominal = goal.gap(own, least);
        let mut drivers: Vec<Driver> = inputs
            .iter()
            .zip(self.changes.iter().zip(best.changes))
            .map(|(input, (own_ends, best_ends))| {
                let at = |end: usize| {
                    let (own, least) = (own + own_ends[end], least + best_ends[end]);
                    if own.is_infinite() && least.is_infinite() {
                        // An input that grounds both concepts says nothing about them.
                        0.0
                    } else {
                        goal.gap(own, least) - nominal
                    }
                };
                Driver {
                    input: input.label(),
                    at_low: at(0),
                    at_high: at(1),
                }
            })
            .filter(|driver| driver.size() > SMALLEST * goal.convert(least))
            .collect();
        drivers.sort_by(|a, b| b.size().total_cmp(&a.size()));
        drivers
    }

    /// The burdens at the ends of each input, divided by the burden at its best estimate.
    fn growths(&self) -> impl Iterator<Item = Ends> {
        let ratios = |ends: &Ends| ends.map(|change| ratio(change, self.solved.burden));
        self.changes.iter().map(ratios)
    }

    /// The low end of the burden. All inputs move together towards the end that lowers it,
    /// each by its share of the whole change.
    ///
    /// This is the same as [`spread`] while the changes are small. Near the edge of what the
    /// concept can fly, one input can change it severalfold. Such changes do not
    /// combine, so this sizes the aircraft again.
    fn low_burden(
        &self,
        inputs: &[Input],
        brief: &Brief,
        models: &Models,
    ) -> Result<f64, SizingError> {
        let mut better = Vec::new();
        for (input, &[at_low, at_high]) in inputs.iter().zip(self.changes) {
            let (bound, change) = if at_low < at_high {
                (Bound::Low, at_low)
            } else {
                (Bound::High, at_high)
            };
            if change < 0.0 {
                better.push((input, bound, -ratio(change, self.solved.burden).ln()));
            }
        }
        let squares: f64 = better.iter().map(|(_, _, size)| size * size).sum();
        let whole = squares.sqrt();
        let (mut brief, mut models) = (brief.clone(), models.clone());
        for (input, bound, size) in better {
            input.shift(bound, size / whole, &mut brief, &mut models)?;
        }
        Ok(self
            .solved
            .burden_with(&brief, &models)?
            .min(self.solved.burden))
    }
}

/// Burden after a change, divided by the burden before it.
fn ratio(change: f64, burden: f64) -> f64 {
    1.0 + change / burden
}

/// Logarithm of how much more one burden grows than another. An input that grounds both
/// concepts says nothing about their order.
fn relative(growth: f64, of_best: f64) -> f64 {
    if growth == of_best {
        0.0
    } else {
        (growth / of_best).ln()
    }
}

/// The range of `value`, from the logarithms of the ratios that each input changes it by.
///
/// Inputs make an aircraft heavier or lighter by a share of its mass, so the shares
/// combine, and no mass falls below zero. When both ends of an input move the value the same
/// way, only the larger counts.
fn spread(changes: impl Iterator<Item = Ends>, value: f64) -> Estimate {
    let mut spread = Spread::default();
    for [at_low, at_high] in changes {
        spread.add(at_low.min(at_high).min(0.0));
        spread.add(at_low.max(at_high).max(0.0));
    }
    let Estimate { low, high, .. } = spread.around(0.0);
    Estimate {
        value,
        low: value * low.exp(),
        high: value * high.exp(),
    }
}

/// How far a burden with its range is behind the least one, in units of the merit.
fn behind(goal: &Goal, least: f64, burden: Estimate) -> Estimate {
    Estimate {
        value: goal.gap(burden.value, least),
        // The burden is zero next to a best concept that cannot fly the mission.
        low: if burden.low > 0.0 {
            goal.gap(burden.low, least)
        } else {
            f64::NEG_INFINITY
        },
        high: goal.gap(burden.high, least),
    }
}

#[cfg(test)]
mod tests;
