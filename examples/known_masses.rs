//! Sizes an aircraft, and sizes it again with a weighed wing and motor.
//!
//! Run it with `cargo run --release --example known_masses`.

mod common;

use mainspar::design::{Aircraft, Concept, Outcome};
use mainspar::mass::SourceId;
use mainspar::sizing::{Brief, Models, size};
use mainspar::updates::{KnownMass, MassUpdates};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (mut brief, models) = (common::brief(), common::models()?);
    let first = lightest(&brief, &models)?;

    let known = vec![
        KnownMass {
            part: "wing".to_owned(),
            mass: 1.20,
            source: SourceId("workshop scale".to_owned()),
        },
        KnownMass {
            part: "motors".to_owned(),
            mass: 0.29,
            source: SourceId("motor data sheet".to_owned()),
        },
    ];
    brief.updates = MassUpdates::new(&first.calculated, known)?;
    let second = lightest(&brief, &models)?;

    for (name, aircraft) in [("calculated", &first), ("with known masses", &second)] {
        println!("{name}: {:.2} kg", aircraft.masses.total());
        for item in &aircraft.masses.items {
            if item.name.0.starts_with("wing") || item.name.0 == "motors" {
                println!("{:>7.3}  {}", item.mass, item.name.0);
            }
        }
    }
    Ok(())
}

fn lightest(brief: &Brief, models: &Models) -> Result<Box<Aircraft>, Box<dyn std::error::Error>> {
    match size(brief, Concept::default(), models, 16)? {
        Outcome::Solved(aircraft) => Ok(aircraft),
        Outcome::DoesNotClose { .. } => Err("no aircraft flies this mission".into()),
    }
}
