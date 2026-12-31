use super::*;
use crate::aero;
use crate::design::Lift;
use crate::fixtures::{brief, models};
use crate::goal::Score;
use crate::material::Bound;
use crate::parallel::try_in_parallel;
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};

fn solved(outcome: &Outcome) -> &Aircraft {
    match outcome {
        Outcome::Solved(aircraft) => aircraft,
        Outcome::DoesNotClose { .. } => panic!("{outcome:?}"),
    }
}

fn sized(brief: &Brief, models: &Models) -> Aircraft {
    solved(&size(brief, Concept::default(), models, 4).unwrap()).clone()
}

/// A design in the middle of the usual ranges.
fn middle(brief: &Brief) -> Unknowns<f64> {
    Unknowns::of(brief, Lift::Plain).map(|variable| 0.5 * (variable.usual.0 + variable.usual.1))
}

fn mass(part: &str) -> Quantity {
    Quantity::Mass(part.to_owned())
}

fn number(quantity: Quantity, value: f64) -> BetterNumber {
    BetterNumber {
        quantity,
        value,
        source: SourceId("a scale".to_owned()),
    }
}

fn line(aircraft: &Aircraft, part: &str) -> f64 {
    let mut lines = aircraft.masses.items.iter();
    lines.find(|item| &*item.name.0 == part).unwrap().mass
}

/// A world that the models are wrong about.
struct World {
    brief: Brief,
    models: Models,
}

/// Constants at one end of their range, and quantities that grow with a power of a dimension
/// more than the models say.
type Errors<'a> = (&'a [(&'a str, Bound)], &'a [(Quantity, &'a str, f64)]);

impl World {
    fn new((constants, laws): Errors) -> Self {
        let mut world = Self {
            brief: brief(),
            models: models(),
        };
        for &(name, bound) in constants {
            if let Ok(properties) = world.brief.properties.shifted(name, bound, 1.0) {
                world.brief.properties = properties;
            } else if let Ok(aerodynamics) = world.models.aerodynamics.shifted(name, bound, 1.0) {
                world.models.aerodynamics = aerodynamics;
            } else {
                world.models.power = world.models.power.shifted(name, bound, 1.0).unwrap();
            }
        }
        let plain = sized(&brief(), &models()).unknowns;
        for (quantity, dimension, power) in laws {
            for step in [1.1, 1.0] {
                let mut design = plain;
                design[*dimension] *= step;
                let models = &world.models;
                let aircraft = evaluate(&brief(), Concept::default(), models, &design).unwrap();
                let right = quantity.calculated(&aircraft).unwrap();
                // The formulas overrate the strength of every wing.
                let share = match quantity {
                    Quantity::WingStrength => 0.8,
                    _ => 1.0,
                };
                let value = right * share * step.powf(*power);
                let numbers = vec![number(quantity.clone(), value)];
                world.brief.correct(Concept::default(), &design, numbers);
            }
        }
        world
    }

    fn fly(&self, design: &Unknowns<f64>) -> Result<Aircraft, SizingError> {
        evaluate(&self.brief, Concept::default(), &self.models, design)
    }

    /// What a careful measurement would give.
    fn measure(&self, design: &Unknowns<f64>) -> Result<Vec<BetterNumber>, SizingError> {
        let aircraft = self.fly(design)?;
        let performance = &aircraft.performance;
        let ratios = aircraft.wing_flex.ratios;
        let drag = performance.drag.total();
        let problem = Problem::new(&self.brief, Concept::default(), &self.models)?;
        let level = Unknowns {
            cruise_shaft_speed: problem.level_shaft_speed(design, drag)?,
            ..*design
        };
        let mut numbers = vec![
            number(Quantity::Drag, drag),
            number(Quantity::StallLift, performance.stall.lift()),
            number(Quantity::Energy, self.fly(&level)?.performance.energy_used),
            number(Quantity::WingStrength, ratios.strength),
        ];
        for part in [
            "wing",
            "body",
            "boom",
            "horizontal tail",
            "vertical tail",
            "motors",
        ] {
            let lines = aircraft.masses.items.iter();
            let of_part = lines.filter(|item| covers(part, &item.name.0));
            numbers.push(number(mass(part), of_part.map(|item| item.mass).sum()));
        }
        Ok(numbers)
    }
}

/// Rounds of corrections must find the best aircraft of a world that the models are wrong
/// about, by up to a factor of 2.7 in the takeoff mass.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn corrections_lead_to_the_best_aircraft() {
    use Bound::{High, Low};
    let cases: [Errors; 12] = [
        (&[("body.drag", High), ("surface.section_drag", Low)], &[]),
        (&[("fittings.share", Low), ("max_lift.section", Low)], &[]),
        (&[("propeller.torque", High), ("body.drag", Low)], &[]),
        (
            &[
                ("surface.section_drag", High),
                ("fittings.share", High),
                ("allowance.as_built", High),
            ],
            &[],
        ),
        (
            &[("allowance.as_built", High)],
            &[(mass("wing"), "wing_thickness", 1.0)],
        ),
        (&[], &[(mass("wing"), "wing_span", 1.5)]),
        (&[], &[(Quantity::Drag, "wing_span", 0.4)]),
        (
            &[("fittings.share", High)],
            &[(mass("wing"), "wing_span", -1.0)],
        ),
        (
            &[("body.drag", High)],
            &[
                (Quantity::Drag, "airspeed", -1.0),
                (mass("wing"), "wing_span", 1.0),
            ],
        ),
        (
            &[],
            &[
                (Quantity::Drag, "wing_chord", 0.6),
                (Quantity::StallLift, "wing_chord", -0.4),
            ],
        ),
        (&[], &[(Quantity::WingStrength, "wing_span", -2.0)]),
        (&[], &[(Quantity::WingStrength, "wing_thickness", 2.0)]),
    ];
    const ALONG: [&str; 4] = ["wing_span", "wing_chord", "wing_thickness", "airspeed"];
    let (brief, models) = (brief(), models());
    let found = try_in_parallel(&cases, |errors| {
        let world = World::new(*errors);
        let best = sized(&world.brief, &world.models).log_burden;
        let numbers = |_: &Brief, designs: &[Unknowns<f64>]| {
            designs.iter().map(|design| world.measure(design)).collect()
        };
        let refined = refine(&brief, Concept::default(), &models, 4, 6, &ALONG, numbers)?;
        let gaps = refined
            .rounds
            .iter()
            .map(|round| solved(round).log_burden - best);
        let last = world.fly(&solved(refined.rounds.last().unwrap()).unknowns)?;
        let excesses = last.requirements.iter().map(|r| r.excess);
        Ok::<_, SizingError>((gaps.collect::<Vec<_>>(), excesses.fold(0.0, f64::max)))
    })
    .unwrap();
    for (index, (gaps, miss)) in found.iter().enumerate() {
        println!("{index}: {gaps:7.4?}, misses a requirement by {miss:.4}");
    }
    let good = |(gaps, miss): &&(Vec<f64>, f64)| gaps.last().unwrap().abs() < 0.01 && *miss < 0.01;
    assert!(found.iter().filter(good).count() >= 8);
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_heavier_body_makes_the_whole_aircraft_heavier() {
    let plain = sized(&brief(), &models());
    let body = mass("body").calculated(&plain).unwrap();
    let mut weighed = brief();
    let numbers = vec![number(mass("body"), body + 0.2)];
    weighed.correct(Concept::default(), &plain.unknowns, numbers);

    let same = evaluate(&weighed, Concept::default(), &models(), &plain.unknowns).unwrap();
    assert!((line(&same, "body") - body - 0.2).abs() < 1e-12);

    let heavier = sized(&weighed, &models());
    let growth = heavier.masses.total() - plain.masses.total();
    println!("0.2 kg more body makes the aircraft {growth:.3} kg heavier");
    assert!(growth > 0.25);
}

/// A builder who builds heavier cannot change what a wing weighs that was on a scale.
#[test]
fn a_weighed_part_no_longer_depends_on_the_models() {
    let (concept, models) = (Concept::default(), models());
    let design = middle(&brief());
    let wing_masses = |brief: &Brief| {
        [Bound::Low, Bound::High].map(|bound| {
            let properties = brief.properties.shifted("allowance.as_built", bound, 1.0);
            let brief = Brief {
                properties: properties.unwrap(),
                ..brief.clone()
            };
            let aircraft = evaluate(&brief, concept, &models, &design).unwrap();
            let lines = aircraft.masses.items.iter();
            lines
                .filter(|item| covers("wing", &item.name.0))
                .map(|item| item.mass)
                .sum::<f64>()
        })
    };
    let [low, high] = wing_masses(&brief());
    assert!(high > 1.1 * low);
    let mut weighed = brief();
    weighed.correct(concept, &design, vec![number(mass("wing"), 1.3)]);
    for mass in wing_masses(&weighed) {
        assert!((mass - 1.3).abs() < 1e-12);
    }
}

/// Otherwise a better mass for the wing spar would also replace the line with its joints.
#[test]
fn a_better_mass_for_one_line_leaves_the_others_alone() {
    let styles = [
        (WingStyle::WoodRibs, TailStyle::Film, BodyStyle::WoodFrame),
        (
            WingStyle::CarbonSparRibs,
            TailStyle::Shell,
            BodyStyle::Shell,
        ),
        (WingStyle::Shell, TailStyle::Shell, BodyStyle::Shell),
    ];
    for (wing, tail, body) in styles {
        let mut brief = brief();
        brief.style = Style {
            wing,
            tail,
            body,
            ..brief.style
        };
        let design = middle(&brief);
        let aircraft = evaluate(&brief, Concept::default(), &models(), &design).unwrap();
        let names = || aircraft.masses.items.iter().map(|item| &*item.name.0);
        for name in names() {
            let own: Vec<_> = names().filter(|other| covers(name, other)).collect();
            assert_eq!(own, [name]);
        }
    }
}

#[test]
fn wrong_corrections_are_errors() {
    let (concept, models) = (Concept::default(), models());
    let design = middle(&brief());
    let error = |numbers: Vec<BetterNumber>| {
        let mut brief = brief();
        brief.correct(concept, &design, numbers);
        match evaluate(&brief, concept, &models, &design) {
            Err(SizingError::Correction(error)) => error,
            other => panic!("{other:?}"),
        }
    };
    let part = |part: &str| number(mass(part), 1.0);
    assert_eq!(
        error(vec![part("rudder")]),
        CorrectionError::NoSuchPart("rudder".to_owned())
    );
    assert_eq!(
        error(vec![part("payload")]),
        CorrectionError::Given("payload".to_owned())
    );
    assert_eq!(
        error(vec![part("wing skin"), part("wing")]),
        CorrectionError::Overlap("wing".to_owned())
    );
    assert_eq!(
        error(vec![number(Quantity::Drag, -1.0)]),
        CorrectionError::NotPositive(-1.0)
    );
}

/// The energy of level flight follows from the drag, so giving both says no more than giving
/// the drag.
#[test]
fn more_drag_does_not_count_twice_in_the_energy() {
    let (brief, models, concept) = (brief(), models(), Concept::default());
    let mut design = middle(&brief);
    let problem = Problem::new(&brief, concept, &models).unwrap();
    let drag = 1.2 * problem.evaluate(&design).unwrap().performance.drag.total();
    design.cruise_shaft_speed = problem.level_shaft_speed(&design, drag).unwrap();
    let level = problem.evaluate(&design).unwrap().performance;
    assert!((level.cruise_power.thrust / drag - 1.0).abs() < 1e-9);

    // The design was still trimmed for less drag when it was checked.
    let mut checked = design;
    checked.cruise_shaft_speed *= 0.95;
    let mut corrected = brief.clone();
    let numbers = vec![
        number(Quantity::Drag, drag),
        number(Quantity::Energy, level.energy_used),
    ];
    corrected.correct(concept, &checked, numbers);
    let again = evaluate(&corrected, concept, &models, &design).unwrap();
    let energy = again.performance.energy_used;
    assert!((energy / level.energy_used - 1.0).abs() < 1e-9);
}

#[test]
fn a_better_drag_of_the_body_changes_only_the_body() {
    let (concept, models) = (Concept::default(), models());
    let mut brief = brief();
    let design = middle(&brief);
    let drag = |brief: &Brief| {
        let aircraft = evaluate(brief, concept, &models, &design);
        aircraft.map(|aircraft| aircraft.performance.drag)
    };
    let before = drag(&brief).unwrap();
    let body = 1.4 * before.body;
    brief.correct(concept, &design, vec![number(Quantity::BodyDrag, body)]);
    let after = drag(&brief).unwrap();
    assert!((after.body / body - 1.0).abs() < 1e-12);
    assert_eq!(aero::Drag { body, ..before }, aero::Drag { body, ..after });

    brief.correct(concept, &design, vec![number(Quantity::Drag, 5.0)]);
    let both = drag(&brief).unwrap_err();
    assert!(matches!(
        both,
        SizingError::Correction(CorrectionError::BodyTwice)
    ));
}

/// Two designs that lie close together, with the scatter of real measurements, say little
/// about an aircraft with a third of the span.
#[test]
fn a_correction_stays_near_what_the_checked_designs_show() {
    let (mut brief, models, concept) = (brief(), models(), Concept::default());
    let design = middle(&brief);
    let calculated = |design: &Unknowns<f64>| {
        let plain = crate::fixtures::brief();
        let aircraft = evaluate(&plain, concept, &models, design).unwrap();
        aircraft.performance.drag.total()
    };
    let mut near = design;
    near.wing_span *= 0.95;
    for (design, ratio) in [(near, 1.04), (design, 1.10)] {
        let numbers = vec![number(Quantity::Drag, ratio * calculated(&design))];
        brief.correct(concept, &design, numbers);
    }
    let mut far = design;
    far.wing_span /= 3.0;
    let aircraft = evaluate(&brief, concept, &models, &far).unwrap();
    let ratio = aircraft.performance.drag.total() / calculated(&far);
    assert!(ratio > 1.10 / 1.5 && ratio < 1.10, "{ratio}");
}

/// A score can open the distance, and the one in the mission then means nothing.
#[test]
fn a_check_uses_the_distance_that_the_design_flew() {
    let (models, concept) = (models(), Concept::default());
    let mut score = Score::new(|flown| flown.distance);
    score.distance = Some((20e3, 500e3));
    let mut brief = Brief {
        goal: Goal::Highest(score),
        ..brief()
    };
    let design = middle(&brief);
    brief.mission.distance = 1.0;
    let energy = evaluate(&brief, concept, &models, &design).unwrap();
    let numbers = vec![number(Quantity::Drag, energy.performance.drag.total())];
    brief.correct(concept, &design, numbers);
    evaluate(&brief, concept, &models, &design).unwrap();
}

/// The spar of a wing that is weaker than the formulas say gets thicker, until the formulas give
/// it as much more strength as it needs.
#[test]
fn a_weaker_wing_gets_a_thicker_spar() {
    let (concept, models) = (Concept::default(), models());
    let mut brief = brief();
    brief.style.wing = WingStyle::WoodRibs;
    let design = middle(&brief);
    let calculated = evaluate(&brief, concept, &models, &design).unwrap();
    brief.correct(concept, &design, vec![number(Quantity::WingStrength, 0.8)]);
    let weaker = evaluate(&brief, concept, &models, &design).unwrap();
    let root = |aircraft: &Aircraft| aircraft.wing_flex.spar[0];
    let near = |ratio: f64, expected: f64| assert!((ratio - expected).abs() < 1e-9, "{ratio}");
    near(root(&calculated).strength.unwrap(), 1.0);
    near(root(&weaker).strength.unwrap(), 1.0 / 0.8);
    near(
        root(&weaker).cap_area / root(&calculated).cap_area,
        1.0 / 0.8,
    );
    assert!(line(&weaker, "wing spar") > line(&calculated, "wing spar"));
}

/// A wing that is less stiff than the formulas say bends and twists further.
#[test]
fn a_softer_wing_bends_and_twists_further() {
    let (concept, models) = (Concept::default(), models());
    let design = middle(&brief());
    let flex = |numbers: Vec<BetterNumber>| {
        let mut brief = brief();
        brief.correct(concept, &design, numbers);
        let aircraft = evaluate(&brief, concept, &models, &design).unwrap();
        aircraft.wing_flex
    };
    let calculated = flex(vec![]);
    let softer = flex(vec![
        number(Quantity::WingBending, 0.8),
        number(Quantity::WingTwist, 0.5),
    ]);
    let near = |ratio: f64, expected: f64| assert!((ratio - expected).abs() < 1e-9, "{ratio}");
    near(softer.tip_rise / calculated.tip_rise, 1.0 / 0.8);
    near(softer.tip_twist / calculated.tip_twist, 1.0 / 0.5);
}
