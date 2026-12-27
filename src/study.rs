//! Sizes several concepts for one mission, and ranks them.
//!
//! The concepts share most of their uncertainty. A battery that holds less energy makes all
//! of them heavier. So each uncertain input moves in every concept at once, and only the
//! change in the *difference* between two concepts counts towards the uncertainty of
//! their order.
//!
//! Some of it is not shared. Two airfoils differ from the model by different amounts, and
//! so do two propellers. Such an input moves alone in the concepts that have the same part.

mod trade;

use crate::design::{Concept, Lift, Motors, Sized, TailShape};
use crate::material::{Bound, Estimate};
use crate::optimize::multipliers;
use crate::sizing::{Brief, Found, Models, Problem, Requirement, SizingError, in_parallel};
use crate::structure::Spread;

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
        self.ranked.iter().skip(1).any(Contender::ties)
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
    pub aircraft: Sized,
    /// Takeoff mass with its 90% range. The high end is infinite when the concept may not
    /// be able to fly the mission.
    pub mass: Estimate,
    /// Takeoff mass above that of the lightest concept, with its 90% range.
    pub behind: Estimate,
    /// What moves `behind`, from the largest change to the smallest.
    pub drivers: Vec<Driver>,
    /// What each number in the mission and the rules costs, from the most expensive to
    /// the cheapest. It is `None` when the mass does not change smoothly.
    pub costs: Option<Vec<Cost>>,
    /// The scaled unknowns of the aircraft, to start other searches from.
    unknowns: Vec<f64>,
}

impl Contender {
    /// Whether this concept may be as light as the lightest, or so close that the difference
    /// means nothing.
    pub fn ties(&self) -> bool {
        let lightest = self.mass.value - self.behind.value;
        self.behind.low < SMALLEST_LEAD * lightest
    }
}

/// A concept that does not fly the mission, with every input at its best estimate.
#[derive(Debug, Clone, PartialEq)]
pub struct Failure {
    pub entry: Entry,
    /// The demands in the way, as in [`crate::design::Outcome::DoesNotClose`].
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
    /// The property that moved, such as `propeller.torque`, and the concepts that it moved
    /// in if not in all.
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

/// How much takeoff mass one number of the mission or the rules costs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cost {
    pub name: &'static str,
    /// Empty for a ratio.
    pub unit: &'static str,
    /// The number as the brief gives it.
    pub value: f64,
    /// Kilograms of takeoff mass for one more unit, if the design adapts.
    pub per_unit: f64,
}

impl Cost {
    /// Kilograms for a number that is 1% larger.
    pub fn per_percent(&self) -> f64 {
        self.per_unit * self.value * 0.01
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
                let aircraft = problem.sized(&x)?;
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

    let concepts: Vec<Concept> = solved.iter().map(|solved| solved.entry.concept).collect();
    let shifts = shifts(brief, models, &concepts);
    let tasks: Vec<_> = shifts
        .iter()
        .flat_map(|shift| solved.iter().map(move |solved| (shift, solved)))
        .collect();
    let changes = in_parallel(&tasks, |(shift, solved)| {
        solved.change_with(shift, brief, models)
    })
    .into_iter()
    .collect::<Result<Vec<f64>, SizingError>>()?;
    let costs = in_parallel(&solved, |solved| solved.costs(brief, models))
        .into_iter()
        .collect::<Result<Vec<_>, SizingError>>()?;

    let count = solved.len();
    let places: Vec<usize> = (0..count).collect();
    let lows = in_parallel(&places, |&index| {
        let own: Vec<f64> = changes.chunks(count).map(|row| row[index]).collect();
        solved[index].low_mass(&shifts, &own, brief, models)
    })
    .into_iter()
    .collect::<Result<Vec<f64>, SizingError>>()?;

    let lightest = solved.first().map_or(0.0, |solved| solved.mass);
    let ranked = solved
        .into_iter()
        .zip(costs)
        .enumerate()
        .map(|(index, (solved, costs))| {
            // One row for each shift, with one change for each concept.
            let rows = changes.chunks(count);
            let own = rows.clone().map(|row| ratio(row[index], solved.mass).ln());
            let to_lightest = rows
                .clone()
                .map(|row| relative(ratio(row[index], solved.mass), ratio(row[0], lightest)));
            let differences = rows.map(|row| difference(row[index], row[0]));
            let mut mass = spread(own, solved.mass);
            mass.low = lows[index];
            Contender {
                mass,
                behind: above(lightest, spread(to_lightest, solved.mass)),
                drivers: drivers(&shifts, differences),
                costs,
                entry: solved.entry,
                aircraft: solved.aircraft,
                unknowns: solved.x,
            }
        })
        .collect();
    Ok(Study { ranked, failed })
}

/// The inputs that let a concept fly when each moves alone. `closest` holds the unknowns of
/// the aircraft that comes closest with every input at its best estimate.
fn flies_with(
    concept: Concept,
    closest: &[f64],
    brief: &Brief,
    models: &Models,
) -> Result<Vec<String>, SizingError> {
    let shifts = shifts(brief, models, &[concept]);
    let flies = in_parallel(&shifts, |shift| {
        match shift.moved(concept, closest, brief, models)? {
            Some((brief, models)) => Problem::new(&brief, concept, &models)?.flies_near(closest),
            None => Ok(false),
        }
    });
    let mut names = Vec::new();
    for (shift, flies) in shifts.iter().zip(flies) {
        if flies? {
            let end = match shift.bound {
                Bound::Low => "low",
                Bound::High => "high",
            };
            names.push(format!("{} at its {end} end", shift.name));
        }
    }
    Ok(names)
}

/// `mass - lightest`, where a concept that cannot fly the mission has an infinite mass.
/// When neither can, the shift says nothing about their order.
fn difference(mass: f64, lightest: f64) -> f64 {
    if mass == lightest {
        0.0
    } else {
        mass - lightest
    }
}

/// Mass after a change, divided by the mass before it.
fn ratio(change: f64, mass: f64) -> f64 {
    1.0 + change / mass
}

/// Logarithm of how much more one mass grows than another. As in [`difference`], a shift
/// that grounds both says nothing.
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
/// combine, and no mass falls below zero. `changes` holds the low and the high end of each
/// input in turn. When both ends move the value the same way, only the larger counts.
fn spread(changes: impl Iterator<Item = f64>, value: f64) -> Estimate {
    let changes: Vec<f64> = changes.collect();
    let mut spread = Spread::default();
    for ends in changes.chunks(2) {
        spread.add(ends.iter().copied().fold(0.0, f64::min));
        spread.add(ends.iter().copied().fold(0.0, f64::max));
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

/// `changes` holds the low and the high end of each input in turn, as `shifts` does.
fn drivers(shifts: &[Shift], changes: impl Iterator<Item = f64>) -> Vec<Driver> {
    let changes: Vec<f64> = changes.collect();
    let mut drivers: Vec<Driver> = shifts
        .chunks(2)
        .zip(changes.chunks(2))
        .map(|(ends, changes)| Driver {
            input: ends[0].describe(),
            at_low: changes[0],
            at_high: changes[1],
        })
        .filter(|driver| driver.size() > 0.0)
        .collect();
    drivers.sort_by(|a, b| b.size().total_cmp(&a.size()));
    drivers
}

/// One uncertain input at one end of its range.
struct Shift {
    name: String,
    bound: Bound,
    model: Model,
    affects: Affects,
}

/// Inputs whose error is that of one airfoil. Concepts with the same kind of wing have
/// nearly the same airfoil.
const OF_AIRFOIL: [&str; 2] = ["surface.section_drag", "max_lift.section"];
/// Inputs whose error is that of one motor, controller, or propeller. Concepts with the
/// same number of motors have nearly the same parts.
const OF_DRIVE: [&str; 6] = [
    "motor_constant.coefficient",
    "no_load_torque.coefficient",
    "greatest_torque.coefficient",
    "propeller.torque",
    "propeller_mass.coefficient",
    "controller_mass.coefficient",
];

/// Inputs whose error is that of the rule for the area of a V tail.
const OF_VEE_TAIL: [&str; 1] = ["vee_tail.area"];

/// The concepts that an error is common to.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Affects {
    All,
    Wings(Lift),
    Drives(Motors),
    Tails(TailShape),
}

impl Affects {
    fn includes(self, concept: Concept) -> bool {
        match self {
            Self::All => true,
            Self::Wings(lift) => concept.lift == lift,
            Self::Drives(motors) => concept.motors == motors,
            Self::Tails(tail) => concept.tail == tail,
        }
    }

    /// The separate errors of one input, for the concepts that are compared.
    fn of(name: &str, concepts: &[Concept]) -> Vec<Self> {
        let candidates = if OF_AIRFOIL.contains(&name) {
            vec![Self::Wings(Lift::Plain), Self::Wings(Lift::Flapped)]
        } else if OF_DRIVE.contains(&name) {
            vec![Self::Drives(Motors::One), Self::Drives(Motors::Two)]
        } else if OF_VEE_TAIL.contains(&name) {
            vec![Self::Tails(TailShape::Vee)]
        } else {
            vec![Self::All]
        };
        let present = |affects: &Self| concepts.iter().any(|concept| affects.includes(*concept));
        candidates.into_iter().filter(present).collect()
    }
}

#[derive(Clone, Copy)]
enum Model {
    Structure,
    Aerodynamics,
    Power,
}

/// The low and the high end of every uncertain input, in turn.
fn shifts(brief: &Brief, models: &Models, concepts: &[Concept]) -> Vec<Shift> {
    let inputs = [
        (Model::Structure, &brief.properties),
        (Model::Aerodynamics, models.aerodynamics.constants()),
        (Model::Power, models.power.constants()),
    ];
    let mut shifts = Vec::new();
    for (model, constants) in inputs {
        for name in constants.uncertain() {
            for affects in Affects::of(name, concepts) {
                for bound in [Bound::Low, Bound::High] {
                    shifts.push(Shift {
                        name: name.to_owned(),
                        bound,
                        model,
                        affects,
                    });
                }
            }
        }
    }
    shifts
}

impl Shift {
    fn describe(&self) -> String {
        let owner = match self.affects {
            Affects::All => return self.name.clone(),
            Affects::Wings(Lift::Plain) => "plain wings",
            Affects::Wings(Lift::Flapped) => "wings with flaps",
            Affects::Drives(Motors::One) => "one motor",
            Affects::Drives(Motors::Two) => "two motors",
            // The name of the input says which tail it is.
            Affects::Tails(_) => return self.name.clone(),
        };
        format!("{} of {owner}", self.name)
    }

    /// Moves the input by a `share` of the way to the end of its range.
    fn apply(&self, share: f64, brief: &mut Brief, models: &mut Models) -> Result<(), SizingError> {
        let (name, bound) = (&self.name, self.bound);
        match self.model {
            Model::Structure => brief.properties = brief.properties.shifted(name, bound, share)?,
            Model::Aerodynamics => {
                models.aerodynamics = models.aerodynamics.shifted(name, bound, share)?;
            }
            Model::Power => models.power = models.power.shifted(name, bound, share)?,
        }
        Ok(())
    }

    /// The brief and the models after the shift, or `None` when it changes nothing for the
    /// aircraft `x`. Most inputs belong to materials that the aircraft does not have.
    fn moved(
        &self,
        concept: Concept,
        x: &[f64],
        brief: &Brief,
        models: &Models,
    ) -> Result<Option<(Brief, Models)>, SizingError> {
        if !self.affects.includes(concept) {
            return Ok(None);
        }
        let nominal = Problem::new(brief, concept, models)?.excesses(x)?;
        let (mut brief, mut models) = (brief.clone(), models.clone());
        self.apply(1.0, &mut brief, &mut models)?;
        let same = Problem::new(&brief, concept, &models)?
            .excesses(x)
            .is_ok_and(|here| here == nominal);
        Ok((!same).then_some((brief, models)))
    }
}

struct Solved {
    entry: Entry,
    aircraft: Sized,
    mass: f64,
    /// The scaled unknowns.
    x: Vec<f64>,
}

impl Solved {
    /// Change of the takeoff mass when the design adapts to a shift. It is infinite when
    /// no aircraft of the concept flies the mission any more.
    fn change_with(
        &self,
        shift: &Shift,
        brief: &Brief,
        models: &Models,
    ) -> Result<f64, SizingError> {
        match shift.moved(self.entry.concept, &self.x, brief, models)? {
            Some((brief, models)) => Ok(self.mass_with(&brief, &models)? - self.mass),
            None => Ok(0.0),
        }
    }

    /// The low end of the takeoff mass. All inputs move together towards the end that makes
    /// the aircraft lighter, each by its share of the whole change.
    ///
    /// This is the same as [`spread`] while the changes are small. Near the edge of what the
    /// concept can fly, one input can change the mass severalfold. Such changes do not
    /// combine, so this sizes the aircraft again.
    fn low_mass(
        &self,
        shifts: &[Shift],
        changes: &[f64],
        brief: &Brief,
        models: &Models,
    ) -> Result<f64, SizingError> {
        let lighter: Vec<(&Shift, f64)> = shifts
            .chunks(2)
            .zip(changes.chunks(2))
            .filter_map(|(ends, changes)| {
                let best = if changes[0] < changes[1] { 0 } else { 1 };
                (changes[best] < 0.0).then(|| (&ends[best], -ratio(changes[best], self.mass).ln()))
            })
            .collect();
        let whole = lighter
            .iter()
            .map(|(_, size)| size * size)
            .sum::<f64>()
            .sqrt();
        let (mut brief, mut models) = (brief.clone(), models.clone());
        for (shift, size) in lighter {
            shift.apply(size / whole, &mut brief, &mut models)?;
        }
        Ok(self.mass_with(&brief, &models)?.min(self.mass))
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
        Ok(problem.sized(&x)?.masses.total())
    }

    /// At the lightest aircraft, a small change of a requirement costs its multiplier times
    /// how much harder it became. The dimensions adapt, but that has no effect of its own.
    fn costs(&self, brief: &Brief, models: &Models) -> Result<Option<Vec<Cost>>, SizingError> {
        let problem = Problem::new(brief, self.entry.concept, models)?;
        let at = |x: &[f64]| multipliers(&problem.values(x)?, x, problem.bounds());
        // The search may have stopped a little short of the lightest aircraft.
        let found = at(&self.x)
            .map(|found| (self.x.clone(), found))
            .or_else(|| {
                let best = problem.search_near(&self.x)?;
                Some((best.x.clone(), at(&best.x)?))
            });
        let Some((x, multipliers)) = found else {
            return Ok(None);
        };
        let nominal = problem.excesses(&x)?;
        let mut costs = Vec::new();
        for number in MISSION_NUMBERS.iter().chain(&RULE_NUMBERS) {
            let mut brief = brief.clone();
            let value = *(number.place)(&mut brief);
            let step = 1e-4 * if value == 0.0 { 1.0 } else { value };
            // The brief may be at the edge of what a mission allows. Then only one side of
            // the number has a value.
            let mut excesses_at = |moved: f64| -> Result<(f64, Vec<f64>), SizingError> {
                *(number.place)(&mut brief) = moved;
                match Problem::new(&brief, self.entry.concept, models) {
                    Ok(problem) => Ok((moved, problem.excesses(&x)?)),
                    Err(SizingError::Mission(_)) => Ok((value, nominal.clone())),
                    Err(error) => Err(error),
                }
            };
            let (low, easier) = excesses_at(value - step)?;
            let (high, harder) = excesses_at(value + step)?;
            if low == high {
                continue;
            }
            let rise: f64 = multipliers
                .iter()
                .zip(harder.iter().zip(&easier))
                .map(|(multiplier, (harder, easier))| multiplier * (harder - easier))
                .sum();
            // The multipliers are for the logarithm of the mass.
            let per_unit = self.mass * rise / (high - low);
            if per_unit != 0.0 {
                costs.push(Cost {
                    name: number.name,
                    unit: number.unit,
                    value,
                    per_unit,
                });
            }
        }
        costs.sort_by(|a, b| b.per_percent().abs().total_cmp(&a.per_percent().abs()));
        Ok(Some(costs))
    }
}

/// A number of the brief that the user can change.
struct Number {
    name: &'static str,
    unit: &'static str,
    place: fn(&mut Brief) -> &mut f64,
}

impl Number {
    fn read(&self, brief: &Brief) -> f64 {
        *(self.place)(&mut brief.clone())
    }
}

const MISSION_NUMBERS: [Number; 8] = [
    Number {
        name: "payload mass",
        unit: "kg",
        place: |b| &mut b.mission.payload.mass,
    },
    Number {
        name: "distance",
        unit: "m",
        place: |b| &mut b.mission.distance,
    },
    Number {
        name: "time limit",
        unit: "s",
        place: |b| &mut b.mission.time_limit,
    },
    Number {
        name: "headwind",
        unit: "m/s",
        place: |b| &mut b.mission.headwind,
    },
    Number {
        name: "stall speed",
        unit: "m/s",
        place: |b| &mut b.mission.stall_speed,
    },
    Number {
        name: "climb rate",
        unit: "m/s",
        place: |b| &mut b.mission.climb_rate,
    },
    Number {
        name: "climb height",
        unit: "m",
        place: |b| &mut b.mission.climb_height,
    },
    Number {
        name: "battery reserve",
        unit: "",
        place: |b| &mut b.mission.battery_reserve,
    },
];

const RULE_NUMBERS: [Number; 13] = [
    Number {
        name: "static margin",
        unit: "chord",
        place: |b| &mut b.rules.static_margin,
    },
    Number {
        name: "manoeuvre load",
        unit: "g",
        place: |b| &mut b.rules.manoeuvre_factor,
    },
    Number {
        name: "gust speed",
        unit: "m/s",
        place: |b| &mut b.rules.gust_speed,
    },
    Number {
        name: "safety factor",
        unit: "",
        place: |b| &mut b.rules.safety_factor,
    },
    Number {
        name: "landing load",
        unit: "g",
        place: |b| &mut b.rules.landing_factor,
    },
    Number {
        name: "speed margin",
        unit: "",
        place: |b| &mut b.rules.speed_margin,
    },
    Number {
        name: "tail volume",
        unit: "",
        place: |b| &mut b.rules.tail_volume,
    },
    Number {
        name: "fin volume",
        unit: "",
        place: |b| &mut b.rules.fin_volume,
    },
    Number {
        name: "boom slope",
        unit: "rad",
        place: |b| &mut b.rules.boom_slope,
    },
    Number {
        name: "greatest tail lift",
        unit: "",
        place: |b| &mut b.rules.tail_max_lift,
    },
    Number {
        name: "propeller over body width",
        unit: "",
        place: |b| &mut b.rules.propeller_to_body,
    },
    Number {
        name: "tail cone length",
        unit: "body widths",
        place: |b| &mut b.rules.tail_cone,
    },
    Number {
        name: "propeller tip speed",
        unit: "m/s",
        place: |b| &mut b.rules.tip_speed,
    },
];

#[cfg(test)]
pub(crate) mod tests;
