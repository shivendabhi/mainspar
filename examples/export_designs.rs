//! Prints the lightest aircraft of every concept as TOML, for `compare/aerosandbox`.
//!
//! Run it with `cargo run --release --example export_designs`.

mod common;

use std::time::Instant;

use mainspar::design::{Concept, Lift, Motors, TailShape};
use mainspar::sizing::{Aircraft, Outcome, size};

const STARTS: usize = 16;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (brief, models) = (common::brief(), common::models()?);
    println!("# Written by examples/export_designs.rs. All values are in SI units.");
    let plain = Concept::default();
    let two_motors = Concept {
        motors: Motors::Two,
        ..plain
    };
    let flaps = Concept {
        lift: Lift::Flapped,
        ..plain
    };
    let flaps_two_motors = Concept {
        lift: Lift::Flapped,
        ..two_motors
    };
    let vee_tail = Concept {
        tail: TailShape::Vee,
        ..plain
    };
    for (name, concept) in [
        ("plain wing, one motor", plain),
        ("plain wing, two motors", two_motors),
        ("flaps, one motor", flaps),
        ("flaps, two motors", flaps_two_motors),
        ("plain wing, one motor, V tail", vee_tail),
    ] {
        let start = Instant::now();
        let outcome = size(&brief, concept, &models, STARTS)?;
        eprintln!("{name}: {:.1} s", start.elapsed().as_secs_f64());
        let Outcome::Solved(aircraft) = outcome else {
            return Err(format!("no aircraft for {name}").into());
        };
        print(name, &aircraft);
    }
    Ok(())
}

fn print(name: &str, aircraft: &Aircraft) {
    let performance = &aircraft.performance;
    let own = &aircraft.unknowns;
    let table = |title: &str, rows: &[(&str, f64)]| {
        println!("\n[\"{name}\".{title}]");
        for (key, value) in rows {
            println!("\"{key}\" = {value:?}");
        }
    };
    table(
        "unknowns",
        &[
            ("airspeed", own.airspeed),
            ("angle", own.angle),
            ("tail_angle", own.tail_angle),
            ("cruise_shaft_speed", own.cruise_shaft_speed),
            ("climb_shaft_speed", own.climb_shaft_speed),
            ("span", own.wing_span),
            ("chord", own.wing_chord),
            ("taper", own.wing_taper),
            ("thickness", own.wing_thickness),
            ("camber", own.wing_camber),
            ("skin", own.wing_skin),
            ("wing_x", own.wing_x),
            ("tail_arm", own.tail_arm),
            ("tail_span", own.tail_span),
            ("body_length", own.body_length),
            ("boom_diameter", own.boom_diameter),
            ("motor_mass", own.motor_mass),
            ("torque_constant", own.torque_constant),
            ("propeller_diameter", own.propeller_diameter),
            ("pitch_ratio", own.propeller_pitch),
            ("battery_mass", own.battery_mass),
        ],
    );
    let drag = &performance.drag;
    table(
        "results",
        &[
            ("takeoff mass", performance.takeoff_mass()),
            ("mass", aircraft.masses.total()),
            ("drag", drag.total()),
            ("induced drag", drag.induced),
            ("surface drag", drag.surfaces),
            ("body drag", drag.body + drag.booms),
            ("stall lift", performance.stall.lift()),
            ("cruise thrust", performance.cruise_power.thrust),
            ("cruise power", performance.cruise_power.chemical_power),
            ("climb power", performance.climb_power.chemical_power),
        ],
    );
    let lines = aircraft.masses.items.iter();
    let masses: Vec<(&str, f64)> = lines.map(|item| (&*item.name.0, item.mass)).collect();
    table("masses", &masses);
    let requirements = aircraft.requirements.iter();
    let excesses: Vec<(&str, f64)> = requirements.map(|r| (r.name, r.excess)).collect();
    table("excesses", &excesses);
}
