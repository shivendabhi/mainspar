//! Sizes an aircraft, and sizes it again with a weighed wing and a measured drag.
//!
//! Run it with `cargo run --release --example corrections`.

mod common;

use mainspar::corrections::{BetterNumber, Quantity};
use mainspar::design::Concept;
use mainspar::mass::SourceId;
use mainspar::sizing::{Aircraft, Brief, Models, Outcome, size};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (mut brief, models) = (common::brief(), common::models()?);
    let concept = Concept::default();
    let first = lightest(&brief, concept, &models)?;

    let wing = BetterNumber {
        quantity: Quantity::Mass("wing".to_owned()),
        value: 1.20,
        source: SourceId("workshop scale".to_owned()),
    };
    let drag = BetterNumber {
        quantity: Quantity::Drag,
        value: 11.5,
        source: SourceId("glide test".to_owned()),
    };
    brief.correct(concept, &first.unknowns, vec![wing, drag]);
    let second = lightest(&brief, concept, &models)?;

    for (name, aircraft) in [("calculated", &first), ("corrected", &second)] {
        println!(
            "{name}: {:.2} kg, drag {:.1} N",
            aircraft.masses.total(),
            aircraft.performance.drag.total()
        );
        for item in &aircraft.masses.items {
            if item.name.0.starts_with("wing") {
                println!("{:>7.3}  {}", item.mass, item.name.0);
            }
        }
    }
    Ok(())
}

fn lightest(
    brief: &Brief,
    concept: Concept,
    models: &Models,
) -> Result<Box<Aircraft>, Box<dyn std::error::Error>> {
    match size(brief, concept, models, 16)? {
        Outcome::Solved(aircraft) => Ok(aircraft),
        Outcome::DoesNotClose { .. } => Err("no aircraft flies this mission".into()),
    }
}
