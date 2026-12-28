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
    let (design, performance) = (&aircraft.design, &aircraft.performance);
    let (wing, power) = (&design.wing, &design.power);
    // Of the level tail that the tail stands for, which has an aspect ratio of 4.
    let tail_span = (design.tail.level_area() * 4.0).sqrt();
    let boom = design.body.boom.as_ref().expect("the sizer adds a boom");
    let table = |title: &str, rows: &[(&str, f64)]| {
        println!("\n[\"{name}\".{title}]");
        for (key, value) in rows {
            println!("\"{key}\" = {value:?}");
        }
    };
    table(
        "unknowns",
        &[
            ("airspeed", aircraft.cruise.airspeed),
            ("angle", aircraft.cruise.angle),
            ("tail_angle", aircraft.cruise.tail_angle),
            ("cruise_shaft_speed", performance.cruise_shaft_speed),
            ("climb_shaft_speed", performance.climb_shaft_speed),
            ("span", wing.surface.span),
            ("chord", wing.surface.root_chord),
            ("taper", wing.surface.tip_chord / wing.surface.root_chord),
            ("thickness", wing.surface.thickness_ratio),
            ("camber", wing.camber),
            ("skin", wing.skin),
            ("wing_x", wing.x),
            ("tail_arm", design.tail.arm),
            ("tail_span", tail_span),
            ("body_length", design.body.length),
            ("boom_diameter", boom.front_diameter),
            ("motor_mass", power.motor.mass),
            ("torque_constant", power.motor.torque_constant),
            ("propeller_diameter", power.propeller.diameter),
            (
                "pitch_ratio",
                power.propeller.pitch / power.propeller.diameter,
            ),
            ("battery_mass", power.battery.mass),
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
            ("body drag", drag.body),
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
