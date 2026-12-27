//! Sizes several concepts for one mission, and ranks them.
//!
//! The concepts share most of their uncertainty. A battery that holds less energy makes all
//! of them heavier. So each uncertain input moves in every concept at once, and only the
//! change in the *difference* between two concepts counts towards the uncertainty of
//! their order.
//!
//! Some of it is not shared. Two airfoils differ from the model by different amounts, and
//! so do two propellers. Such an input moves alone in the concepts that have the same part.

mod cost;
mod trade;
mod uncertainty;

use crate::design::Concept;
use crate::material::{Bound, Estimate, Spread};
use crate::parallel::try_in_parallel;
use crate::sizing::{Aircraft, Brief, Found, Models, Problem, Requirement, SizingError};
use uncertainty::Input;

pub use cost::Cost;
pub use trade::{Curve, Trade, trades};

/// One concept to compare, with the name that the results use.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub name: String,
    pub concept: Concept,
}

/// The concepts that fly the mission, and those that do not.
#[derive(Debug, Clone, PartialEq)]
pub struct Study {
    /// From the lightest to the heaviest.
    pub ranked: Vec<Contender>,
    pub failed: Vec<Failure>,
}

impl Study {
    /// The lightest concept, unless another one ties with it, or one that failed may fly
    /// after all.
    pub fn winner(&self) -> Option<&Contender> {
        let certain = !self.is_tie() && self.failed.iter().all(Failure::is_certain);
        self.ranked.first().filter(|_| certain)
    }

    /// Whether another concept may be as light as the lightest.
    pub fn is_tie(&self) -> bool {
        self.ranked.iter().skip(1).any(Contender::is_near_lightest)
    }

    /// Whether this concept ties for the lowest mass. The lightest does when another one
    /// ties with it.
    pub fn ties(&self, contender: &Contender) -> bool {
        self.is_tie() && contender.is_near_lightest()
    }
}

/// The low end of a lead must be above this share of the lightest mass, or it does not
/// count. The ranges hold only errors that someone listed. For two concepts that are nearly
/// alike those cancel, and the range shrinks to a few grams. An assumption.
const SMALLEST_LEAD: f64 = 0.01;

/// A concept that flies the mission.
#[derive(Debug, Clone, PartialEq)]
pub struct Contender {
    pub entry: Entry,
    pub aircraft: Aircraft,
    /// Takeoff mass with its 90% range. The high end is infinite when the concept may not
    /// be able to fly the mission.
    pub mass: Estimate,
    /// Takeoff mass above that of the lightest concept, with its 90% range.
    pub behind: Estimate,
    /// What moves `behind`, from the largest change to the smallest.
    pub drivers: Vec<Driver>,
    /// What the numbers of the mission and the rules cost, from the most expensive to
    /// the cheapest. It is `None` when the mass does not change smoothly.
    pub costs: Option<Vec<Cost>>,
    /// The scaled unknowns of the aircraft, to start other searches from.
    unknowns: Vec<f64>,
}

impl Contender {
    /// Whether this concept may be as light as the lightest, or so close that the difference
    /// means nothing.
    fn is_near_lightest(&self) -> bool {
        let lightest = self.mass.value - self.behind.value;
        self.behind.low < SMALLEST_LEAD * lightest
    }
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
    /// In kilograms, as is `at_high`.
    pub at_low: f64,
    pub at_high: f64,
}

impl Driver {
    fn size(&self) -> f64 {
        self.at_low.abs().max(self.at_high.abs())
    }
}

/// Sizes every entry from `starts` points, and ranks them by takeoff mass. More starts take
/// longer, and are less likely to miss the lightest aircraft. The examples use 16.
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
            Found::Lightest(x) => {
                let aircraft = problem.aircraft(&x)?;
                solved.push(Solved {
                    entry: entry.clone(),
                    mass: aircraft.masses.total(),
                    aircraft,
                    x,
                });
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
    solved.sort_by(|a, b| a.mass.total_cmp(&b.mass));
    Ok(Study {
        ranked: rank(&solved, brief, models)?,
        failed,
    })
}

/// Works out the ranges and the costs of `solved`, which starts with the lightest.
fn rank(solved: &[Solved], brief: &Brief, models: &Models) -> Result<Vec<Contender>, SizingError> {
    if solved.is_empty() {
        return Ok(vec![]);
    }
    let concepts: Vec<Concept> = solved.iter().map(|solved| solved.entry.concept).collect();
    let inputs = Input::all(brief, models, &concepts);
    let pairs: Vec<_> = solved
        .iter()
        .flat_map(|solved| inputs.iter().map(move |input| (solved, input)))
        .collect();
    let changes = try_in_parallel(&pairs, |(solved, input)| {
        solved.changes(input, brief, models)
    })?;
    let moved: Vec<Moved> = solved
        .iter()
        .zip(changes.chunks(inputs.len()))
        .map(|(solved, changes)| Moved { solved, changes })
        .collect();
    try_in_parallel(&moved, |own| own.against(&moved[0], &inputs, brief, models))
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

/// The lightest aircraft of one concept, with every input at its best estimate.
struct Solved {
    entry: Entry,
    aircraft: Aircraft,
    mass: f64,
    /// The scaled unknowns.
    x: Vec<f64>,
}

impl Solved {
    fn changes(&self, input: &Input, brief: &Brief, models: &Models) -> Result<Ends, SizingError> {
        let [at_low, at_high] = BOUNDS.map(|bound| self.change(input, bound, brief, models));
        Ok([at_low?, at_high?])
    }

    /// Change of the takeoff mass when the design adapts to an input at one end of its
    /// range. It is infinite when no aircraft of the concept flies the mission any more.
    fn change(
        &self,
        input: &Input,
        bound: Bound,
        brief: &Brief,
        models: &Models,
    ) -> Result<f64, SizingError> {
        match input.at(bound, self.entry.concept, &self.x, brief, models)? {
            Some((brief, models)) => Ok(self.mass_with(&brief, &models)? - self.mass),
            None => Ok(0.0),
        }
    }

    /// Takeoff mass when the design adapts to another brief and other models.
    fn mass_with(&self, brief: &Brief, models: &Models) -> Result<f64, SizingError> {
        /// For the few cases where the search from the known answer fails.
        const STARTS: usize = 4;
        let problem = Problem::new(brief, self.entry.concept, models)?;
        let x = match problem.search_near(&self.x) {
            Some(best) => best.x,
            None => match problem.search(STARTS)? {
                Found::Lightest(x) => x,
                Found::Nothing { .. } => return Ok(f64::INFINITY),
            },
        };
        Ok(problem.aircraft(&x)?.masses.total())
    }
}

/// A concept, and how much its mass changes with each input.
struct Moved<'a> {
    solved: &'a Solved,
    changes: &'a [Ends],
}

impl Moved<'_> {
    fn against(
        &self,
        lightest: &Moved,
        inputs: &[Input],
        brief: &Brief,
        models: &Models,
    ) -> Result<Contender, SizingError> {
        let Solved {
            entry,
            aircraft,
            mass,
            x,
        } = self.solved;
        let growths = self.growths().map(|ends| ends.map(f64::ln));
        let relative_growths = self
            .growths()
            .zip(lightest.growths())
            .map(|(own, other)| [relative(own[0], other[0]), relative(own[1], other[1])]);
        Ok(Contender {
            entry: entry.clone(),
            aircraft: aircraft.clone(),
            mass: Estimate {
                low: self.low_mass(inputs, brief, models)?,
                ..spread(growths, *mass)
            },
            behind: above(lightest.solved.mass, spread(relative_growths, *mass)),
            drivers: drivers(inputs, self.changes, lightest.changes),
            costs: self.solved.costs(brief, models)?,
            unknowns: x.clone(),
        })
    }

    /// The masses at the ends of each input, divided by the mass at its best estimate.
    fn growths(&self) -> impl Iterator<Item = Ends> {
        let ratios = |ends: &Ends| ends.map(|change| ratio(change, self.solved.mass));
        self.changes.iter().map(ratios)
    }

    /// The low end of the takeoff mass. All inputs move together towards the end that makes
    /// the aircraft lighter, each by its share of the whole change.
    ///
    /// This is the same as [`spread`] while the changes are small. Near the edge of what the
    /// concept can fly, one input can change the mass severalfold. Such changes do not
    /// combine, so this sizes the aircraft again.
    fn low_mass(
        &self,
        inputs: &[Input],
        brief: &Brief,
        models: &Models,
    ) -> Result<f64, SizingError> {
        let mut lighter = Vec::new();
        for (input, &[at_low, at_high]) in inputs.iter().zip(self.changes) {
            let (bound, change) = if at_low < at_high {
                (Bound::Low, at_low)
            } else {
                (Bound::High, at_high)
            };
            if change < 0.0 {
                lighter.push((input, bound, -ratio(change, self.solved.mass).ln()));
            }
        }
        let squares: f64 = lighter.iter().map(|(_, _, size)| size * size).sum();
        let whole = squares.sqrt();
        let (mut brief, mut models) = (brief.clone(), models.clone());
        for (input, bound, size) in lighter {
            input.shift(bound, size / whole, &mut brief, &mut models)?;
        }
        Ok(self
            .solved
            .mass_with(&brief, &models)?
            .min(self.solved.mass))
    }
}

/// Mass after a change, divided by the mass before it.
fn ratio(change: f64, mass: f64) -> f64 {
    1.0 + change / mass
}

/// Logarithm of how much more one mass grows than another. An input that grounds both
/// concepts says nothing about their order.
fn relative(growth: f64, of_lightest: f64) -> f64 {
    if growth == of_lightest {
        0.0
    } else {
        (growth / of_lightest).ln()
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

/// How far a mass is above the lightest one.
fn above(lightest: f64, mass: Estimate) -> Estimate {
    Estimate {
        value: mass.value - lightest,
        // The mass is zero next to a lightest concept that cannot fly the mission.
        low: if mass.low > 0.0 {
            mass.low - lightest
        } else {
            f64::NEG_INFINITY
        },
        high: mass.high - lightest,
    }
}

/// What moves a concept against the lightest one, from the changes of both.
fn drivers(inputs: &[Input], own: &[Ends], of_lightest: &[Ends]) -> Vec<Driver> {
    // Two infinite masses have no difference.
    let difference = |own: f64, other: f64| if own == other { 0.0 } else { own - other };
    let mut drivers: Vec<Driver> = inputs
        .iter()
        .zip(own.iter().zip(of_lightest))
        .map(|(input, (own, other))| Driver {
            input: input.label(),
            at_low: difference(own[0], other[0]),
            at_high: difference(own[1], other[1]),
        })
        .filter(|driver| driver.size() > 0.0)
        .collect();
    drivers.sort_by(|a, b| b.size().total_cmp(&a.size()));
    drivers
}

#[cfg(test)]
mod tests;
