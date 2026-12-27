//! The demands of the mission worked out again, in steps that a reader can redo with a
//! calculator.
//!
//! Each result starts from the numbers above it as they are printed. The lift coefficient,
//! drag, thrust, and powers come from the models, so the steps do not check those.

use super::figure::Figure;
use crate::design::{Motors, Sized};
use crate::loads::GRAVITY;
use crate::sizing::{BRIEF, Brief};
use crate::study::Contender;

const SECONDS_PER_HOUR: f64 = 3600.0;
/// Rounding of the printed numbers can miss a demand by this share.
pub(super) const ROUNDING: f64 = 1e-3;

pub(super) struct Check {
    pub title: &'static str,
    pub steps: Vec<Step>,
    /// Names of the two results to compare, and the results.
    pub available: (&'static str, Figure),
    pub needed: (&'static str, Figure),
}

pub(super) struct Step {
    pub name: String,
    /// How the number follows from those above it. It is empty for a number to start from.
    pub formula: &'static str,
    pub figure: Figure,
}

impl Check {
    /// What is left over, as a share of what is needed.
    pub fn margin(&self) -> f64 {
        self.available.1.value / self.needed.1.value - 1.0
    }

    pub fn holds(&self) -> bool {
        self.margin() >= -ROUNDING
    }
}

/// Collects steps, and gives back each number as printed for the steps that follow.
#[derive(Default)]
struct Steps(Vec<Step>);

impl Steps {
    fn start(&mut self, name: impl Into<String>, figure: Figure) -> f64 {
        self.follow(name, "", figure)
    }

    fn follow(&mut self, name: impl Into<String>, formula: &'static str, figure: Figure) -> f64 {
        let value = figure.value;
        self.0.push(Step {
            name: name.into(),
            formula,
            figure,
        });
        value
    }

    fn weight(&mut self, aircraft: &Sized) -> f64 {
        let mass = self.start("takeoff mass m", calculated(aircraft.masses.total(), "kg"));
        let gravity = self.start(
            "gravity g",
            Figure::sourced(GRAVITY, "m/s²", "standard gravity"),
        );
        self.follow("weight W", "m · g", calculated(mass * gravity, "N"))
    }
}

fn calculated(value: f64, unit: &'static str) -> Figure {
    Figure::calculated(value, unit)
}

fn given(value: f64, unit: &'static str) -> Figure {
    Figure::sourced(value, unit, BRIEF)
}

pub(super) fn checks(brief: &Brief, contender: &Contender, energy_per_mass: Figure) -> [Check; 4] {
    let aircraft = &contender.aircraft;
    [
        stall(brief, aircraft),
        climb(brief, aircraft, contender.entry.concept.motors),
        battery(brief, aircraft, energy_per_mass),
        weight(aircraft),
    ]
}

fn stall(brief: &Brief, aircraft: &Sized) -> Check {
    let mut steps = Steps::default();
    let wing = &aircraft.design.wing.surface;
    let stall = &aircraft.performance.stall;
    let weight = steps.weight(aircraft);
    let density = steps.start(
        "air density ρ",
        calculated(brief.mission.air().density, "kg/m³"),
    );
    let speed = steps.start(
        "highest stall speed V",
        given(brief.mission.stall_speed, "m/s"),
    );
    let pressure = steps.follow(
        "dynamic pressure q",
        "½ · ρ · V²",
        calculated(0.5 * density * speed * speed, "N/m²"),
    );
    let span = steps.start("wing span b", calculated(wing.span, "m"));
    let root = steps.start("root chord c₁", calculated(wing.root_chord, "m"));
    let tip = steps.start("tip chord c₂", calculated(wing.tip_chord, "m"));
    let area = steps.follow(
        "wing area S",
        "½ · b · (c₁ + c₂)",
        calculated(0.5 * span * (root + tip), "m²"),
    );
    let exact_pressure = 0.5 * brief.mission.air().density * brief.mission.stall_speed.powi(2);
    let coefficient = steps.start(
        "greatest lift coefficient of the wing C",
        calculated(stall.wing.lift / (exact_pressure * wing.area()), ""),
    );
    let wing_lift = steps.follow(
        "lift of the wing L₁",
        "C · q · S",
        calculated(coefficient * pressure * area, "N"),
    );
    let tail_lift = steps.start(
        "lift of the tail in trim L₂",
        calculated(stall.tail_lift, "N"),
    );
    Check {
        title: "Stall",
        steps: steps.0,
        available: (
            "greatest lift, L₁ + L₂",
            calculated(wing_lift + tail_lift, "N"),
        ),
        needed: ("weight, W", calculated(weight, "N")),
    }
}

fn climb(brief: &Brief, aircraft: &Sized, motors: Motors) -> Check {
    let mut steps = Steps::default();
    let performance = &aircraft.performance;
    let weight = steps.weight(aircraft);
    let speed = steps.start("airspeed V", calculated(aircraft.cruise.airspeed, "m/s"));
    let drag = &performance.drag;
    let parts = [
        ("drag from making lift", drag.induced),
        ("drag of the wing and tail surfaces", drag.surfaces),
        ("drag of the body and boom", drag.body),
        ("drag of joints and fittings", drag.fittings),
        ("drag of the flap gaps", drag.flap_gaps),
        ("drag of the motor housings", drag.pods),
    ];
    let mut sum = 0.0;
    for (name, part) in parts {
        if part != 0.0 {
            sum += steps.start(name, calculated(part, "N"));
        }
    }
    let drag = steps.follow("drag D", "sum of the drag above", calculated(sum, "N"));
    let rate = steps.start(
        "lowest climb rate R",
        given(brief.mission.climb_rate, "m/s"),
    );
    let force = steps.follow(
        "force to climb F",
        "W · R / V",
        calculated(weight * rate / speed, "N"),
    );
    let power = &performance.climb_power;
    let thrust = steps.start("thrust T of all propellers", calculated(power.thrust, "N"));
    let torque = steps.start(
        "torque Q of one motor",
        calculated(power.shaft_torque, "N m"),
    );
    let shaft_speed = steps.start(
        "shaft speed ω",
        calculated(performance.climb_shaft_speed, "rad/s"),
    );
    let count = steps.start("motors n", given(motors.count(), ""));
    steps.follow(
        "propeller efficiency, which must be below one",
        "T · V / (n · Q · ω)",
        calculated(thrust * speed / (count * torque * shaft_speed), ""),
    );
    Check {
        title: "Climb",
        steps: steps.0,
        available: ("thrust, T", calculated(thrust, "N")),
        needed: ("drag and climb, D + F", calculated(drag + force, "N")),
    }
}

fn battery(brief: &Brief, aircraft: &Sized, energy_per_mass: Figure) -> Check {
    let mut steps = Steps::default();
    let (mission, performance) = (&brief.mission, &aircraft.performance);
    let distance = steps.start("distance d", given(mission.distance, "m"));
    let speed = steps.start("airspeed V", calculated(aircraft.cruise.airspeed, "m/s"));
    let wind = steps.start("headwind U", given(mission.headwind, "m/s"));
    let time = steps.follow(
        "flight time t",
        "d / (V - U)",
        calculated(distance / (speed - wind), "s"),
    );
    let height = steps.start("height of the climb h", given(mission.climb_height, "m"));
    let rate = steps.start("climb rate R", given(mission.climb_rate, "m/s"));
    let climb_time = steps.follow("climb time t₁", "h / R", calculated(height / rate, "s"));
    let cruise = steps.start(
        "battery power in cruise P₁",
        calculated(performance.cruise_power.chemical_power, "W"),
    );
    let climb = steps.start(
        "battery power in the climb P₂",
        calculated(performance.climb_power.chemical_power, "W"),
    );
    let avionics = steps.start("power of the avionics P₃", given(brief.avionics.power, "W"));
    let thrust = steps.start(
        "thrust in cruise T",
        calculated(performance.cruise_power.thrust, "N"),
    );
    steps.follow(
        "share of P₁ that moves the aircraft, which must be below one",
        "T · V / P₁",
        calculated(thrust * speed / cruise, ""),
    );
    let energy = cruise * (time - climb_time) + climb * climb_time + avionics * time;
    let mass = steps.start(
        "battery mass M",
        calculated(aircraft.design.power.battery.mass, "kg"),
    );
    let density = steps.start("energy of a kilogram of battery e", energy_per_mass);
    let reserve = steps.start(
        "share left at landing r",
        given(mission.battery_reserve, ""),
    );
    Check {
        title: "Battery",
        steps: steps.0,
        available: (
            "usable energy, M · e · (1 - r)",
            calculated(mass * density * (1.0 - reserve), "Wh"),
        ),
        needed: (
            "energy used, (P₁ · (t - t₁) + P₂ · t₁ + P₃ · t) / 3600",
            calculated(energy / SECONDS_PER_HOUR, "Wh"),
        ),
    }
}

fn weight(aircraft: &Sized) -> Check {
    let mut steps = Steps::default();
    let sum: f64 = aircraft
        .masses
        .items
        .iter()
        .map(|item| {
            let figure = Figure::new(item.mass, "kg", item.basis.clone());
            steps.start(item.name.0.to_string(), figure)
        })
        .sum();
    // The unknown that every load and force was worked out with.
    let lifted = aircraft.performance.lift / GRAVITY;
    Check {
        title: "Weight",
        steps: steps.0,
        available: (
            "mass that the wing holds up in cruise",
            calculated(lifted, "kg"),
        ),
        needed: ("sum of the parts", calculated(sum, "kg")),
    }
}
