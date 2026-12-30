//! Checks that the body of a sized aircraft holds, up to a takeoff mass of 17 kg.
//!
//! The body hangs from the wing at one point, the quarter chord. What lies in front of the wing
//! and what lies behind it bend the body as two cantilevers. In flight, the air pushes the tail
//! down with its limit load while the wing pulls the body up with its own. On landing, every mass
//! weighs `landing_factor` times as much. All loads are ultimate.

use std::f64::consts::PI;

use super::geometry::{BOOM_OVERLAP, NOSE_LENGTH};
use super::*;
use crate::design::Motors;
use crate::fixtures::{brief, models};
use crate::loads::{GRAVITY, LimitLoads, LoadRequirements};
use crate::parallel::in_parallel;
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};

/// Of birch plywood of 6.5 mm along its faces, from the Handbook of Finnish Plywood, table 3-2.
const PLYWOOD_COMPRESSION: f64 = 29.3e6;
/// Of birch plywood in the plane of the sheet, from table 3-7 there.
const PLYWOOD_SHEAR: f64 = 9.5e6;
/// Of a fabric at 0/90. Performance Composites has 90 MPa for cured prepreg. Hand layup gets the
/// same share of it as in compression, 250 of 570 MPa.
const LAMINATE_SHEAR: f64 = 39e6;
/// Radius of the circle of screws that holds a motor. No model has it. This is a small one.
const SCREW_CIRCLE: f64 = 0.008;

struct Case {
    body: BodyStyle,
    motors: Motors,
    landing_gear: bool,
    payload: f64,
    /// Width and height of the payload.
    side: f64,
}

impl Case {
    fn brief(&self) -> Brief {
        let mut brief = brief();
        brief.mission.payload.mass = self.payload;
        brief.mission.payload.size = [0.3, self.side, self.side];
        let (wing, tail) = match self.body {
            BodyStyle::WoodFrame => (WingStyle::WoodRibs, TailStyle::Film),
            BodyStyle::Shell => (WingStyle::Shell, TailStyle::Shell),
        };
        brief.style = Style {
            wing,
            tail,
            body: self.body,
            landing_gear: self.landing_gear,
        };
        brief
    }
}

/// An aircraft and its loads.
struct Loaded<'a> {
    case: &'a Case,
    brief: Brief,
    aircraft: Aircraft,
    requirements: LoadRequirements,
    limit: LimitLoads<f64>,
}

impl<'a> Loaded<'a> {
    fn new(case: &'a Case, models: &Models) -> Self {
        let brief = case.brief();
        let concept = Concept {
            motors: case.motors,
            ..Concept::default()
        };
        let Outcome::Solved(aircraft) = size(&brief, concept, models, 2).unwrap() else {
            panic!("no aircraft for {} kg", case.payload);
        };
        let requirements = brief.rules.loads(&brief.mission, aircraft.cruise.airspeed);
        let mass = aircraft.performance.takeoff_mass();
        Self {
            limit: requirements.limit_loads(&aircraft.design.wing.surface, mass),
            case,
            brief,
            aircraft: *aircraft,
            requirements,
        }
    }

    fn property(&self, name: &str) -> f64 {
        self.brief.properties.get(name).unwrap()
    }

    fn mass_of(&self, name: &str) -> f64 {
        let mut items = self.aircraft.masses.items.iter();
        items.find(|item| item.name.0 == name).unwrap().mass
    }

    /// Ultimate force on each kilogram, in flight and on landing.
    fn accelerations(&self) -> [f64; 2] {
        let mass = self.aircraft.performance.takeoff_mass();
        let limit = [
            self.limit.wing / mass,
            self.requirements.landing_factor * GRAVITY,
        ];
        limit.map(|acceleration| acceleration * self.requirements.safety_factor)
    }

    /// Where each force pulls the body down, and how large it is. The body and the payload are
    /// spread out in small pieces.
    fn forces(&self, acceleration: f64, tail_load: f64) -> Vec<(f64, f64)> {
        const PIECES: usize = 20;
        let design = &self.aircraft.design;
        let (wing_x, length) = (design.wing.x, design.body.length);
        let mut forces = vec![(wing_x + design.tail.arm, tail_load)];
        for item in &self.aircraft.masses.items {
            let (name, weight) = (&*item.name.0, item.mass * acceleration);
            let half_payload = 0.5 * self.brief.mission.payload.size[0];
            let (from, to) = match name {
                _ if name.starts_with("wing") => continue,
                "landing gear" | "motor pods" => continue,
                "motors" | "propellers" | "speed controllers"
                    if self.case.motors == Motors::Two =>
                {
                    continue;
                }
                "payload" => (wing_x - half_payload, wing_x + half_payload),
                _ if name.starts_with("body") => (0.0, length),
                _ => (item.position[0], item.position[0]),
            };
            forces.extend((0..PIECES).map(|piece| {
                let share = (piece as f64 + 0.5) / PIECES as f64;
                (from + (to - from) * share, weight / PIECES as f64)
            }));
        }
        // The end of the body and the front of the boom hold the boom as a couple.
        let front = length - BOOM_OVERLAP;
        let (outside, mut forces): (Vec<_>, Vec<_>) = forces.iter().partition(|(x, _)| *x > length);
        let load: f64 = outside.iter().map(|(_, force)| force).sum();
        let rear = (outside.iter())
            .map(|(x, force)| force * (x - front) / BOOM_OVERLAP)
            .sum();
        forces.extend([(length, rear), (front, load - rear)]);
        forces
    }

    /// The lowest margin of each part.
    fn margins(&self) -> Vec<(&'static str, f64)> {
        let tail = &self.aircraft.design.tail;
        let area = tail.surface.area().max(tail.fin.unwrap().area());
        let tail_load = self.limit.tail_pressure * area * self.requirements.safety_factor;
        let [flight, landing] = self.accelerations();
        let mut margins = vec![];
        for forces in [self.forces(flight, tail_load), self.forces(landing, 0.0)] {
            margins.extend(self.beam_margins(&forces));
            margins.push(("boom socket, plate", self.socket_margin(&forces)));
        }
        margins.push(("wing and gear mounts", self.mount_margin()));
        if self.case.motors == Motors::One {
            margins.extend(self.firewall_margins(flight.max(landing)));
        }
        margins
    }

    /// The longerons or the skin, all along the body.
    fn beam_margins(&self, forces: &[(f64, f64)]) -> Vec<(&'static str, f64)> {
        const STATIONS: usize = 200;
        let design = &self.aircraft.design;
        let (body, wing_x) = (&design.body, design.wing.x);
        (0..=STATIONS)
            .flat_map(|station| {
                let x = body.length * station as f64 / STATIONS as f64;
                let outside =
                    forces.iter().filter(
                        |(place, _)| {
                            if x < wing_x { *place <= x } else { *place >= x }
                        },
                    );
                let (mut shear, mut moment) = (0.0, 0.0);
                for (place, force) in outside {
                    shear += force;
                    moment += force * (place - x).abs();
                }
                // The tail load also acts on the fin, sideways.
                let depth = body.width.min(body.height) * body.size_at(x);
                match self.case.body {
                    BodyStyle::WoodFrame => self.longeron_margins(x, depth, moment),
                    BodyStyle::Shell => self.skin_margins(0.5 * depth, shear, moment),
                }
            })
            .collect()
    }

    /// Spruce in the front half of the body and balsa in the rear half, as the mass has it. Two
    /// longerons are pushed and two are pulled. They buckle between the posts with hinged ends.
    fn longeron_margins(&self, x: f64, depth: f64, moment: f64) -> Vec<(&'static str, f64)> {
        let length = self.aircraft.design.body.length;
        let wood = if x < 0.5 * length { "spruce" } else { "balsa" };
        let density = 0.5 * (self.property("spruce.density") + self.property("balsa.density"));
        let area = self.mass_of("body longerons") / (4.0 * length * density);
        let push = moment / (2.0 * (depth - area.sqrt()));
        let modulus = self.property(&format!("{wood}.modulus"));
        let bay = self.property("practice.truss_bay");
        let buckles = PI.powi(2) * modulus * area.powi(2) / 12.0 / bay.powi(2);
        let strength = self.property(&format!("{wood}.strength"));
        vec![
            ("longerons, buckling", buckles / push),
            ("longerons, compression", strength * area / push),
        ]
    }

    /// NASA SP-8007 (2020), section 4.1.2. A cylinder in bending buckles at the stress of one that
    /// is pressed evenly, times the factor of equations 62 and 63.
    fn skin_margins(&self, radius: f64, shear: f64, moment: f64) -> Vec<(&'static str, f64)> {
        let skin = |name: &str| self.property(&format!("carbon_laminate.{name}"));
        let (modulus, shear_modulus) = (skin("modulus"), skin("shear_modulus"));
        let fibre = self.property("practice.shell_body_fabric");
        let laminate = fibre * (1.0 + self.property("practice.resin_ratio"));
        let thickness = laminate / skin("density");
        let stress = moment / (PI * radius.powi(2) * thickness);
        let shear_stress = shear / (PI * radius * thickness);

        let knockdown = 1.0 - 0.731 * (1.0 - (-(radius / thickness).sqrt() / 16.0).exp());
        // The lowest load of Donnell's equations is for waves at 45 degrees to the fibres, where
        // a fabric is soft. Poisson's ratio is left out. The root is 1 for an isotropic skin.
        let softness =
            ((0.5 + shear_modulus / modulus) / (0.5 + modulus / (4.0 * shear_modulus))).sqrt();
        let buckles = knockdown * softness * modulus * thickness / (radius * 3_f64.sqrt());
        vec![
            ("skin, buckling", buckles / stress),
            ("skin, strength", skin("strength") / stress),
            ("skin, shear", LAMINATE_SHEAR / shear_stress),
        ]
    }

    fn plate_thickness(&self) -> f64 {
        self.property(match self.case.body {
            BodyStyle::WoodFrame => "practice.wood_body_plate",
            BodyStyle::Shell => "practice.shell_body_plate",
        })
    }

    /// The boom presses on the edge of a hole in one plate at each end of the overlap. The rear
    /// one gets the larger force.
    fn socket_margin(&self, forces: &[(f64, f64)]) -> f64 {
        let body = &self.aircraft.design.body;
        let bearing = body.boom.unwrap().front_diameter * self.plate_thickness();
        let at_end = forces.iter().filter(|(x, _)| *x == body.length);
        let rear: f64 = at_end.map(|(_, force)| force).sum();
        PLYWOOD_COMPRESSION * bearing / rear
    }

    /// Each mount is a square plate that rests on both sides of the body. Its bolts are on the
    /// centre line, where they bend it most. The wing pulls with its whole lift. The struts of a
    /// landing gear are one piece, so they bend each other and not the plate.
    fn mount_margin(&self) -> f64 {
        let width = self.aircraft.design.body.width;
        let strength = self.property("plywood.strength");
        let mass = self.aircraft.performance.takeoff_mass();
        let [flight, landing] = self.accelerations().map(|acceleration| acceleration * mass);
        let needed = |load: f64| (6.0 * load * width / 4.0 / (width * strength)).sqrt();
        let gear = if self.case.landing_gear { landing } else { 0.0 };
        let both: f64 = [flight, gear]
            .map(|load| needed(load).max(self.plate_thickness()))
            .iter()
            .sum();
        let plates = width.powi(2) * self.property("plywood.density");
        (self.mass_of("body wing and gear mounts") / plates / both).powi(2)
    }

    /// The motor sits in the middle of the plate at the end of the nose, which rests on the body
    /// on two sides. In the shell body that plate is a former.
    fn firewall_margins(&self, acceleration: f64) -> [(&'static str, f64); 2] {
        let aircraft = &self.aircraft;
        let safety_factor = self.requirements.safety_factor;
        let climb = &aircraft.performance.climb_power;
        let power = climb.shaft_torque * aircraft.performance.climb_shaft_speed;
        let disc = PI * 0.25 * aircraft.design.power.propeller.diameter.powi(2);
        // No propeller pulls harder at a standstill.
        let thrust = (2.0 * aircraft.cruise.air.density * disc * power.powi(2)).cbrt();
        let mass: f64 = ["motors", "propellers", "speed controllers"]
            .map(|name| self.mass_of(name))
            .iter()
            .sum();
        let hanging = mass * acceleration * 0.5 * NOSE_LENGTH;

        let width = aircraft.design.body.width;
        let solid = match self.case.body {
            BodyStyle::WoodFrame => width,
            BodyStyle::Shell => 0.6 * width,
        };
        let thickness = self.plate_thickness();
        let moment = thrust * safety_factor * width / 4.0 + hanging / 2.0;
        let bending = 6.0 * moment / (solid * thickness.powi(2));
        let torque = climb.shaft_torque * safety_factor;
        let shear = torque / (2.0 * PI * SCREW_CIRCLE.powi(2) * thickness);
        [
            (
                "motor mount, bending",
                self.property("plywood.strength") / bending,
            ),
            ("motor mount, torque", PLYWOOD_SHEAR / shear),
        ]
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_body_holds_its_loads() {
    let case = |body, motors, landing_gear, payload, side| Case {
        body,
        motors,
        landing_gear,
        payload,
        side,
    };
    let (wood, shell) = (BodyStyle::WoodFrame, BodyStyle::Shell);
    let cases = [
        case(wood, Motors::One, false, 1.0, 0.06),
        case(wood, Motors::Two, true, 2.0, 0.12),
        case(wood, Motors::One, false, 4.0, 0.08),
        case(wood, Motors::One, true, 6.5, 0.12),
        case(wood, Motors::Two, false, 8.5, 0.12),
        case(shell, Motors::One, false, 1.0, 0.06),
        case(shell, Motors::Two, true, 2.0, 0.12),
        case(shell, Motors::One, false, 4.0, 0.08),
        case(shell, Motors::One, true, 4.7, 0.12),
        case(shell, Motors::Two, false, 6.8, 0.12),
    ];
    let models = models();
    let results = in_parallel(&cases, |case| {
        let loaded = Loaded::new(case, &models);
        (loaded.aircraft.masses.total(), loaded.margins())
    });
    for body in [wood, shell] {
        let mut lowest: Vec<(&str, f64, f64)> = vec![];
        for (case, (mass, margins)) in cases.iter().zip(&results) {
            if case.body != body {
                continue;
            }
            for &(part, margin) in margins {
                match lowest.iter_mut().find(|(known, ..)| *known == part) {
                    Some(low) if low.1 <= margin => {}
                    Some(low) => *low = (part, margin, *mass),
                    None => lowest.push((part, margin, *mass)),
                }
            }
        }
        for (part, margin, mass) in lowest {
            println!("{body:?} at {mass:.1} kg, {part}: {margin:.2}");
            // The mounts are as thick as their loads need, up to rounding.
            assert!(margin > 1.0 - 1e-9, "{part} of {body:?} at {mass:.1} kg");
        }
    }
    let heaviest = results.iter().map(|(mass, _)| *mass).fold(0.0, f64::max);
    assert!(heaviest > 16.5, "{heaviest} kg");
}
