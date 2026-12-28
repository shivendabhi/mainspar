use super::*;
use crate::fixtures::{brief, models};
use crate::material::Bound;
use crate::parallel::try_in_parallel;
use crate::sizing::evaluate;

fn solved(outcome: &Outcome) -> &Aircraft {
    match outcome {
        Outcome::Solved(aircraft) => aircraft,
        Outcome::DoesNotClose { .. } => panic!("{outcome:?}"),
    }
}

fn sized(brief: &Brief, models: &Models) -> Aircraft {
    solved(&size(brief, Concept::default(), models, 4).unwrap()).clone()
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
                let value = quantity.calculated(&aircraft).unwrap() * step.powf(*power);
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
        let mut numbers = vec![
            number(Quantity::Drag, performance.drag.total()),
            number(Quantity::StallLift, performance.stall.lift()),
            number(Quantity::Energy, performance.energy_used),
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
    let cases: [Errors; 10] = [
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
    ];
    const ALONG: [&str; 4] = ["wing_span", "wing_chord", "wing_thickness", "airspeed"];
    let (brief, models) = (brief(), models());
    let found = try_in_parallel(&cases, |errors| {
        let world = World::new(*errors);
        let best = sized(&world.brief, &world.models).log_burden;
        let numbers = |design: &Unknowns<f64>| world.measure(design);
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
    for (gaps, miss) in &found {
        println!("{gaps:7.4?}, misses a requirement by {miss:.4}");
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

/// An error in the density of the skin cannot change what a wing weighs that was on a scale.
#[test]
fn a_weighed_part_no_longer_depends_on_the_models() {
    let (concept, models) = (Concept::default(), models());
    let design = Unknowns::from_array(
        Unknowns::of(&brief(), concept.lift)
            .into_array()
            .map(|variable| 0.5 * (variable.usual.0 + variable.usual.1)),
    );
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

#[test]
fn wrong_corrections_are_errors() {
    let (concept, models) = (Concept::default(), models());
    let design = Unknowns::from_array(
        Unknowns::of(&brief(), concept.lift)
            .into_array()
            .map(|variable| 0.5 * (variable.usual.0 + variable.usual.1)),
    );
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
