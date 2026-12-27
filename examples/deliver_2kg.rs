//! Sizes one aircraft that carries 2 kg over 100 km in an hour, and prints it.
//!
//! Run it with `cargo run --release --example deliver_2kg`.

mod common;

use mainspar::design::Concept;
use mainspar::sizing::{Outcome, size};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let concept = Concept::default();
    let (brief, models) = (common::brief(), common::models()?);

    let aircraft = match size(&brief, concept, &models, 16)? {
        Outcome::Solved(aircraft) => aircraft,
        Outcome::DoesNotClose { limiting } => {
            println!("No aircraft flies this mission. In the way:");
            for demand in limiting {
                println!("{:>6.1}%  {}", demand.excess * 100.0, demand.name);
            }
            return Ok(());
        }
    };
    let wing = &aircraft.design.wing.surface;
    println!("takeoff mass  {:.2} kg", aircraft.masses.total());
    println!("wing span     {:.2} m", wing.span);
    println!("wing area     {:.3} m2", wing.area());
    println!("airspeed      {:.1} m/s", aircraft.cruise.airspeed);
    println!("\nmass in kg");
    for item in &aircraft.masses.items {
        println!("{:>7.3}  {}", item.mass, item.name.0);
    }
    println!("\nrequirements that hold the design back");
    for requirement in &aircraft.requirements {
        if requirement.is_tight() {
            println!("  {}", requirement.name);
        }
    }
    println!("\ndimensions at the edge of what the models cover");
    for name in &aircraft.at_model_limit {
        println!("  {name}");
    }
    Ok(())
}
