//! Compares four concepts that carry 2 kg over 100 km in an hour.
//!
//! Run it with `cargo run --release --example compare_concepts`.

mod common;

use mainspar::design::{Concept, Lift, Motors};
use mainspar::study::{Contender, Entry, compare};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let entries = [
        ("plain wing, one motor", Lift::Plain, Motors::One),
        ("plain wing, two motors", Lift::Plain, Motors::Two),
        ("flaps, one motor", Lift::Flapped, Motors::One),
        ("flaps, two motors", Lift::Flapped, Motors::Two),
    ]
    .map(|(name, lift, motors)| Entry {
        name: name.to_owned(),
        concept: Concept {
            lift,
            motors,
            ..Concept::default()
        },
    });
    let study = compare(&common::brief(), &entries, &common::models()?, 16)?;

    println!(
        "{:24} {:>7} {:>16} {:>9} {:>16}",
        "concept", "kg", "90% range", "behind", "90% range"
    );
    for contender in &study.ranked {
        let (mass, behind) = (&contender.merit, &contender.behind);
        println!(
            "{:24} {:>7.2} {:>7.2} to {:>5.2} {:>9.2} {:>7.2} to {:>5.2}{}",
            contender.entry.name,
            mass.value,
            mass.low,
            mass.high,
            behind.value,
            behind.low,
            behind.high,
            if study.ties(contender) { "  tie" } else { "" }
        );
    }
    for failure in &study.failed {
        println!("{:24} does not fly the mission", failure.entry.name);
    }
    match study.winner() {
        Some(winner) => println!("\nThe lightest is {}.", winner.entry.name),
        None if study.ranked.is_empty() => println!("\nNo concept flies this mission."),
        None if !study.is_tie() => println!("\nNo clear winner."),
        None => {
            let tied = study.ranked.iter().filter(|c| study.ties(c));
            let names: Vec<_> = tied.map(|c| c.entry.name.as_str()).collect();
            println!("\nA tie between: {}.", names.join("; "));
        }
    }
    study.ranked.iter().for_each(explain);
    Ok(())
}

fn explain(contender: &Contender) {
    println!("\n{}", contender.entry.name);
    if !contender.drivers.is_empty() {
        println!("  what moves the difference, in kg at the low and high end");
    }
    for driver in contender.drivers.iter().take(5) {
        println!(
            "  {:>7.2} {:>7.2}  {}",
            driver.at_low, driver.at_high, driver.input
        );
    }
    match &contender.sensitivities {
        Some(sensitivities) => {
            println!("  kg for 1% more");
            for sensitivity in sensitivities.iter().take(10) {
                println!("  {:>7.3}  {}", sensitivity.per_percent(), sensitivity.name);
            }
        }
        None => println!("  the mass does not change smoothly here"),
    }
}
