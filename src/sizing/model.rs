//! Turns one set of unknowns into an aircraft and its requirements.

use serde::Deserialize;

use crate::Scalar;
use crate::aero::Flight;
use crate::design::{
    Battery, Body, Boom, Concept, Design, Drag, Lift, Motor, Motors, Performance, Power, Propeller,
    Surface, Tail, TailShape, Wing,
};
use crate::loads::{GRAVITY, LoadRequirements, larger};
use crate::mass::{Basis, MassItem, MassList, SourceId};
use crate::material::{Estimate, Properties, PropertyError};
use crate::mission::{Mission, MissionError, Rules, check_all, is_positive, is_zero_or_more};
use crate::power::{OperatingPoint, Places};
use crate::sizing::{Models, SizingError};
use crate::structure::{Construction, Style, boom_slope, mass_list};
use crate::updates::MassUpdates;

const ADDS_UP: &str = "takeoff mass adds up";
const THRUST_IN_CRUISE: &str = "thrust in cruise";

/// Source of the numbers in a [`Brief`].
pub(crate) const BRIEF: &str = "your brief";

/// What to size an aircraft for, and how it is built.
#[derive(Debug, Clone, PartialEq)]
pub struct Brief {
    pub mission: Mission,
    pub rules: Rules,
    pub style: Style,
    /// Materials, allowances, and stock sizes. Start from [`Properties::standard`].
    pub properties: Properties,
    pub avionics: Avionics,
    /// Voltage of the full battery with no current.
    pub battery_voltage: f64,
    /// Known masses. They replace calculated ones at every step of the sizing.
    pub updates: MassUpdates,
}

impl Brief {
    fn check(&self) -> Result<(), MissionError> {
        self.mission.check()?;
        self.rules.check()?;
        let Avionics {
            mass,
            power,
            flap_mass,
        } = self.avionics;
        check_all([
            (is_zero_or_more(mass), "an avionics mass of zero or more"),
            (is_zero_or_more(power), "an avionics power of zero or more"),
            (is_zero_or_more(flap_mass), "a flap mass of zero or more"),
            (
                is_positive(self.battery_voltage),
                "a battery voltage above zero",
            ),
        ])
    }
}

/// Autopilot, radio, servos, and wiring.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Avionics {
    pub mass: f64,
    /// Drawn for the whole flight.
    pub power: f64,
    /// Extra servos and hinges of a flapped wing. Plain wings do not use it.
    pub flap_mass: f64,
}

/// One requirement of a sized aircraft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Requirement<T> {
    pub name: &'static str,
    /// How far the aircraft misses the requirement. Zero or less meets it, and zero means
    /// that the requirement holds the design back.
    pub excess: T,
    pub measure: Measure,
}

impl<T: Scalar> Requirement<T> {
    /// Whether the design has no room left in this requirement.
    pub fn is_tight(&self) -> bool {
        self.excess.re() > -1e-4
    }

    /// Whether this is a law of physics that every design meets exactly, and not a demand
    /// that someone could relax.
    pub fn is_balance(&self) -> bool {
        [ADDS_UP, THRUST_IN_CRUISE].contains(&self.name)
    }
}

/// What the excess of a requirement is measured in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Measure {
    /// A share of the limit.
    Share,
    Metres,
    /// The mean chord of the wing.
    Chords,
}

pub(super) struct Variable {
    pub name: &'static str,
    pub low: f64,
    pub high: f64,
    /// Range of the starting points.
    pub usual: (f64, f64),
    scale: Scale,
}

enum Scale {
    /// The optimizer sees the logarithm.
    Ratio,
    /// The optimizer sees the value divided by this.
    Linear(f64),
}

impl Variable {
    pub fn scaled(&self, value: f64) -> f64 {
        match self.scale {
            Scale::Ratio => value.ln(),
            Scale::Linear(unit) => value / unit,
        }
    }

    pub fn unscaled<T: Scalar>(&self, scaled: T) -> T {
        match self.scale {
            Scale::Ratio => scaled.exp(),
            Scale::Linear(unit) => scaled * unit,
        }
    }
}

fn ratio(name: &'static str, low: f64, high: f64, usual: (f64, f64)) -> Variable {
    Variable {
        name,
        low,
        high,
        usual,
        scale: Scale::Ratio,
    }
}

fn linear(name: &'static str, low: f64, high: f64, usual: (f64, f64), unit: f64) -> Variable {
    Variable {
        name,
        low,
        high,
        usual,
        scale: Scale::Linear(unit),
    }
}

pub(super) const DEMANDS: usize = 4;
pub(super) const COUNT: usize = 20;
/// Place of the wing camber among the unknowns.
pub(super) const CAMBER: usize = 9;

/// The unknowns of a concept, in the order that [`Aircraft::evaluate`] reads them.
pub(super) fn variables(lift: Lift) -> [Variable; COUNT] {
    // Bora does not know thinner airfoils at their greatest lift.
    let thinnest = match lift {
        Lift::Plain => 0.09,
        Lift::Flapped => 0.12,
    };
    [
        ratio("airspeed", 10.0, 80.0, (30.0, 45.0)),
        linear("angle of attack", -0.10, 0.20, (0.0, 0.06), 0.2),
        linear("tail angle", -0.20, 0.20, (-0.04, 0.02), 0.2),
        ratio("shaft speed in cruise", 100.0, 3000.0, (500.0, 1000.0)),
        ratio("shaft speed in the climb", 100.0, 3000.0, (600.0, 1200.0)),
        ratio("wing span", 0.8, 12.0, (2.0, 4.5)),
        ratio("wing chord", 0.08, 1.5, (0.20, 0.45)),
        ratio("wing taper", 0.4, 1.0, (0.45, 0.95)),
        ratio("wing thickness", thinnest, 0.18, (thinnest + 0.01, 0.16)),
        // The model of the greatest lift covers 2% camber and more.
        linear("wing camber", 0.02, 0.05, (0.025, 0.045), 0.05),
        ratio("wing position", 0.15, 4.0, (0.45, 0.8)),
        ratio("tail arm", 0.3, 6.0, (0.8, 1.5)),
        ratio("tail span", 0.15, 4.0, (0.5, 1.0)),
        ratio("body length", 0.3, 5.0, (0.8, 1.3)),
        ratio("boom diameter", 0.01, 0.15, (0.02, 0.05)),
        ratio("motor mass", 0.03, 2.0, (0.15, 0.5)),
        ratio("motor torque constant", 0.003, 0.3, (0.015, 0.04)),
        ratio("propeller diameter", 0.15, 1.0, (0.3, 0.5)),
        ratio("propeller pitch", 0.4, 1.4, (0.6, 1.1)),
        ratio("battery mass", 0.2, 60.0, (2.0, 7.0)),
    ]
}

/// Span of the horizontal tail divided by its chord.
const TAIL_ASPECT_RATIO: f64 = 4.0;
/// Height of the fin divided by its chord.
const FIN_ASPECT_RATIO: f64 = 1.5;
const TAIL_THICKNESS: f64 = 0.10;
/// Angle by which the wing tips point down, in radians. It keeps the tips flying
/// when the root stalls.
const WASHOUT: f64 = 0.035;
/// Space between the payload and the walls of the body.
const CLEARANCE: f64 = 0.01;
/// Length of the body in front of the battery, for its nose and a motor.
const NOSE_LENGTH: f64 = 0.08;
/// Length that the avionics take, behind the payload.
const AVIONICS_LENGTH: f64 = 0.12;
/// Length of one battery cell. The common round cells are 65 to 70 mm long.
const CELL_LENGTH: f64 = 0.07;
/// Length of the boom inside the body.
const BOOM_OVERLAP: f64 = 0.15;
/// Rear diameter of the boom divided by its front diameter.
const BOOM_TAPER: f64 = 0.6;

pub(super) struct Aircraft<'a> {
    brief: &'a Brief,
    concept: Concept,
    models: &'a Models,
    construction: Construction,
    /// Mass of the housings divided by the mass of motors on the wing.
    pod_share: Estimate,
    /// Mass of the flap servos, with the range of what they weigh once built in.
    flap_mass: Estimate,
    /// Width and height of the body, around the payload.
    section: [f64; 2],
}

/// One aircraft with its flight conditions and requirements.
pub(super) struct State<T> {
    pub takeoff_mass: T,
    pub design: Design<T>,
    pub masses: MassList<T>,
    pub calculated: MassList<T>,
    pub cruise: Flight<T>,
    pub performance: Performance<T>,
    /// What the mission asks for.
    pub demands: [Requirement<T>; DEMANDS],
    /// Physics, sizes that fit together, and design rules.
    pub limits: Vec<Requirement<T>>,
}

struct Balanced<T> {
    masses: MassList<T>,
    calculated: MassList<T>,
    fits: Vec<Requirement<T>>,
}

impl<T> State<T> {
    pub fn requirements(&self) -> impl Iterator<Item = &Requirement<T>> {
        self.demands.iter().chain(&self.limits)
    }
}

impl<'a> Aircraft<'a> {
    pub fn new(
        brief: &'a Brief,
        concept: Concept,
        models: &'a Models,
    ) -> Result<Self, SizingError> {
        brief.check()?;
        // The panels of a V tail lie flatter with less. Close to the wake of the wing, the
        // lattice gives them a false force.
        const FLATTEST: f64 = 0.004;
        check_all([(
            concept.tail != TailShape::Vee
                || brief.rules.fin_volume >= FLATTEST * brief.rules.tail_volume,
            "a fin volume of at least 0.004 times the tail volume for a V tail",
        )])?;
        let construction = brief.style.construction(&brief.properties)?;
        let [_, width, height] = brief
            .mission
            .payload
            .size
            .map(|size| size + 2.0 * CLEARANCE);
        let allowance = |name: &str, mass: f64| {
            let Estimate { value, low, high } = brief.properties.estimate(name)?;
            Ok::<_, PropertyError>(Estimate {
                value: value * mass,
                low: low * mass,
                high: high * mass,
            })
        };
        Ok(Self {
            brief,
            concept,
            models,
            pod_share: allowance("allowance.motor_pods", 1.0)?,
            flap_mass: allowance("allowance.flap_hardware", brief.avionics.flap_mass)?,
            section: construction.body.cross_section.around(width, height),
            construction,
        })
    }

    pub fn evaluate<T: Scalar>(&self, unknowns: &[T; COUNT]) -> Result<State<T>, SizingError> {
        let &[
            airspeed,
            angle,
            tail_angle,
            cruise_shaft_speed,
            climb_shaft_speed,
            ref dimensions @ ..,
        ] = unknowns;
        let (mission, rules) = (&self.brief.mission, &self.brief.rules);
        let aerodynamics = &self.models.aerodynamics;
        let design = self.design(dimensions);
        let cruise = Flight {
            air: mission.air(),
            airspeed,
            angle,
            tail_angle,
        };

        // In trim, the centre of gravity is where the lift acts.
        let forces = aerodynamics.forces(&design, &cruise)?;
        // In level flight the lift is the weight.
        let weight = forces.lift;
        if weight.re() <= 0.0 {
            return Err(SizingError::NoLift);
        }
        let takeoff_mass = weight / GRAVITY;
        let drag_parts = Drag {
            induced: forces.induced_drag,
            surfaces: forces.surface_drag,
            body: forces.body_drag,
            fittings: forces.fittings_drag,
            flap_gaps: match self.concept.lift {
                Lift::Plain => T::from(0.0),
                Lift::Flapped => aerodynamics.flap_gap_drag(&forces),
            },
            pods: match self.concept.motors {
                Motors::One => T::from(0.0),
                Motors::Two => aerodynamics.pod_drag(&design.power.motor, &cruise) * 2.0,
            },
        };
        let drag = drag_parts.total();
        let balance = -forces.moment_about(T::from(0.0)) / forces.lift;
        let loads = rules.loads(mission, airspeed);
        let Balanced {
            masses,
            calculated,
            fits: mut limits,
        } = self.balance(&design, &loads, takeoff_mass, balance)?;
        limits.push(at_most(ADDS_UP, masses.total(), takeoff_mass));

        let neutral_point = aerodynamics.neutral_point(&design, &cruise)?;
        let stall = aerodynamics.stall(
            &design,
            self.concept.lift,
            &mission.air(),
            mission.stall_speed,
            balance,
        )?;
        let static_margin = (neutral_point - balance) / design.wing.surface.mean_chord();
        limits.extend(self.tail_limits(
            &design,
            &loads,
            takeoff_mass,
            static_margin,
            stall.tail_lift,
        )?);

        let climb_force = weight * mission.climb_rate / airspeed;
        let (cruise_power, cruise_limits) =
            self.run_power(&design, airspeed, cruise_shaft_speed, CRUISE_LIMITS)?;
        let (climb_power, climb_limits) =
            self.run_power(&design, airspeed, climb_shaft_speed, CLIMB_LIMITS)?;
        limits.push(at_least(THRUST_IN_CRUISE, cruise_power.thrust, drag));
        if self.concept.motors == Motors::One {
            let [width, height] = self.section;
            limits.push(at_least(
                "propeller around the body",
                design.power.propeller.diameter,
                T::from(rules.propeller_to_body * 0.5 * (width + height)),
            ));
        }
        limits.extend(cruise_limits);
        limits.extend(climb_limits);

        let climb_time = mission.climb_height / mission.climb_rate;
        let cruise_time = mission.cruise_time(airspeed);
        // The aircraft covers distance while it climbs, and must not arrive before the top.
        let ground_speed = airspeed - mission.headwind;
        limits.push(at_most(
            "climb before arrival",
            ground_speed * climb_time,
            T::from(mission.distance),
        ));
        limits.push(at_most("headwind", T::from(mission.headwind), airspeed));
        let energy = cruise_power.chemical_power * cruise_time
            + (climb_power.chemical_power - cruise_power.chemical_power) * climb_time
            + cruise_time * self.brief.avionics.power;
        let stored = self.models.power.stored_energy(&design.power.battery);
        let demands = [
            at_least("stall speed", stall.lift(), weight),
            at_least(
                "arrival in time",
                airspeed,
                T::from(mission.slowest_cruise()),
            ),
            at_least("climb rate", climb_power.thrust, drag + climb_force),
            at_most(
                "battery energy",
                energy,
                stored * (1.0 - mission.battery_reserve),
            ),
        ];
        Ok(State {
            takeoff_mass,
            design,
            masses,
            calculated,
            cruise,
            performance: Performance {
                lift: forces.lift,
                drag: drag_parts,
                stall,
                cruise_shaft_speed,
                cruise_power,
                climb_shaft_speed,
                climb_power,
                stored_energy: stored,
            },
            demands,
            limits,
        })
    }

    /// Stability, and what the tail and its boom must be able to do.
    fn tail_limits<T: Scalar>(
        &self,
        design: &Design<T>,
        loads: &LoadRequirements<T>,
        takeoff_mass: T,
        static_margin: T,
        lift_at_stall: T,
    ) -> Result<[Requirement<T>; 5], SizingError> {
        let (mission, rules) = (&self.brief.mission, &self.brief.rules);
        let tail = &design.tail;
        let wing = &design.wing.surface;
        let volume = tail.level_area() * tail.arm / (wing.area() * wing.mean_chord());
        let slope = boom_slope(design, &self.construction, loads, takeoff_mass)?;
        let pressure = 0.5 * mission.air().density * mission.stall_speed.powi(2);
        let greatest_lift = tail.lifting_area() * (pressure * rules.tail_max_lift);
        Ok([
            at_least_in(
                Measure::Chords,
                "static margin",
                static_margin,
                T::from(rules.static_margin),
            ),
            at_least("tail size", volume, T::from(rules.tail_volume)),
            at_most("boom stiffness", slope, T::from(rules.boom_slope)),
            at_most("tail lift at the stall", lift_at_stall, greatest_lift),
            at_most("tail download at the stall", -lift_at_stall, greatest_lift),
        ])
    }

    /// The power system at one shaft speed, and the limits of its parts.
    fn run_power<T: Scalar>(
        &self,
        design: &Design<T>,
        airspeed: T,
        shaft_speed: T,
        [voltage, current, battery_current, tip_speed]: [&'static str; 4],
    ) -> Result<(OperatingPoint<T>, [Requirement<T>; 4]), SizingError> {
        let point = self.models.power.operate(
            &design.power,
            self.concept.motors,
            self.brief.mission.air(),
            airspeed,
            shaft_speed,
        )?;
        let limits = [
            at_most(voltage, point.motor_voltage, point.battery_voltage),
            at_most(current, point.motor_current, point.greatest_motor_current),
            at_most(
                battery_current,
                point.battery_current,
                point.greatest_battery_current,
            ),
            at_most(
                tip_speed,
                design.power.propeller.diameter * shaft_speed * 0.5,
                T::from(self.brief.rules.tip_speed),
            ),
        ];
        Ok((point, limits))
    }

    fn design<T: Scalar>(&self, unknowns: &[T]) -> Design<T> {
        let &[
            span,
            root_chord,
            taper,
            thickness_ratio,
            camber,
            wing_x,
            arm,
            tail_span,
            body_length,
            boom_diameter,
            motor_mass,
            torque_constant,
            diameter,
            pitch_ratio,
            battery_mass,
        ] = unknowns
        else {
            unreachable!("`evaluate` passes the unknowns of the design");
        };
        let wing = Surface {
            span,
            root_chord,
            tip_chord: root_chord * taper,
            thickness_ratio,
        };
        let fin_area = wing.area() * span * self.brief.rules.fin_volume / arm;
        let [width, height] = self.section.map(T::from);
        Design {
            wing: Wing {
                surface: wing,
                x: wing_x,
                camber,
                washout: T::from(WASHOUT),
            },
            tail: self.tail(tail_span, fin_area, arm),
            body: Body {
                length: body_length,
                width,
                height,
                boom: Some(Boom {
                    count: 1,
                    length: wing_x + arm - body_length + BOOM_OVERLAP,
                    front_diameter: boom_diameter,
                    rear_diameter: boom_diameter * BOOM_TAPER,
                }),
            },
            power: Power {
                motor: Motor {
                    mass: motor_mass,
                    torque_constant,
                },
                propeller: Propeller {
                    diameter,
                    pitch: diameter * pitch_ratio,
                },
                battery: Battery {
                    mass: battery_mass,
                    voltage: T::from(self.brief.battery_voltage),
                },
            },
        }
    }

    /// A tail that does the work of a level tail with span `level_span` and of a fin with
    /// area `fin_area`.
    fn tail<T: Scalar>(&self, level_span: T, fin_area: T, arm: T) -> Tail<T> {
        let straight = |span: T, chord: T| Surface {
            span,
            root_chord: chord,
            tip_chord: chord,
            thickness_ratio: T::from(TAIL_THICKNESS),
        };
        match self.concept.tail {
            TailShape::Conventional => {
                let fin_height = (fin_area * FIN_ASPECT_RATIO).sqrt();
                Tail {
                    surface: straight(level_span, level_span / TAIL_ASPECT_RATIO),
                    dihedral: T::from(0.0),
                    fin: Some(straight(fin_height, fin_height / FIN_ASPECT_RATIO)),
                    arm,
                    // The wing sits on the body, and the tail on a boom at mid height.
                    height: T::from(self.section[1] * -0.5),
                }
            }
            // The panels have the area of the level tail and the fin together. Their
            // dihedral splits it between the two.
            TailShape::Vee => {
                let level_area = level_span * level_span / TAIL_ASPECT_RATIO;
                let area = (level_area + fin_area) * self.models.aerodynamics.vee_tail_area();
                let span = (area * TAIL_ASPECT_RATIO).sqrt();
                Tail {
                    surface: straight(span, span / TAIL_ASPECT_RATIO),
                    dihedral: (fin_area / level_area).sqrt().atan(),
                    fin: None,
                    arm,
                    // The boom leaves the top of the body, so that the panels stay above
                    // the wake of the wing. Panels that cross a wake line get a false
                    // thrust.
                    height: T::from(0.0),
                }
            }
        }
    }

    /// The mass lists, with the battery where it puts the centre of gravity at
    /// `balance`.
    fn balance<T: Scalar>(
        &self,
        design: &Design<T>,
        loads: &LoadRequirements<T>,
        takeoff_mass: T,
        balance: T,
    ) -> Result<Balanced<T>, SizingError> {
        const BATTERY: &str = "battery";
        let zero = T::from(0.0);
        let wing = [design.wing.x, zero, zero];
        let payload = self.brief.mission.payload;
        let motors = match self.concept.motors {
            Motors::One => [T::from(0.5 * NOSE_LENGTH), zero, zero],
            // In front of the wing.
            Motors::Two => [
                design.wing.x - design.wing.surface.root_chord * 0.4,
                zero,
                zero,
            ],
        };
        let places = Places {
            motors,
            propellers: motors,
            controllers: motors,
            // The battery moves below, to balance the aircraft.
            battery: wing,
        };
        let half_payload = 0.5 * payload.size[0];
        let avionics = [
            design.wing.x + (half_payload + 0.5 * AVIONICS_LENGTH),
            zero,
            zero,
        ];
        let given = || Basis::Sourced(SourceId(BRIEF.to_owned()));
        let item = |name: &'static str, mass: f64, position, basis| MassItem {
            name: name.into(),
            mass: T::from(mass),
            position,
            basis,
        };
        let mut equipment =
            self.models
                .power
                .mass_items(&design.power, self.concept.motors, &places);
        if self.concept.motors == Motors::Two {
            let both = design.power.motor.mass * 2.0;
            let Estimate { value, low, high } = self.pod_share;
            let basis = Basis::Assumed {
                low: both.re() * low,
                high: both.re() * high,
            };
            equipment.push(MassItem {
                mass: both * value,
                ..item("motor pods", 0.0, motors, basis)
            });
        }
        equipment.push(item("payload", payload.mass, wing, given()));
        equipment.push(item(
            "avionics",
            self.brief.avionics.mass,
            avionics,
            given(),
        ));
        if self.concept.lift == Lift::Flapped {
            let Estimate { value, low, high } = self.flap_mass;
            let basis = Basis::Assumed { low, high };
            equipment.push(item("flap servos", value, wing, basis));
        }
        let mut calculated =
            mass_list(design, &self.construction, loads, takeoff_mass, &equipment)?;
        let mut masses = self.brief.updates.apply(calculated.clone());

        let total = masses.total();
        let (mut battery_mass, mut moment) = (zero, zero);
        for item in &masses.items {
            if item.name.0 == BATTERY {
                battery_mass += item.mass;
            } else {
                moment += item.mass * item.position[0];
            }
        }
        let position = (total * balance - moment) / battery_mass;
        for item in masses.items.iter_mut().chain(&mut calculated.items) {
            if item.name.0 == BATTERY {
                item.position[0] = position;
            }
        }

        // From front to rear, the body holds the battery, payload, and avionics.
        let body = &design.body;
        // The space around the payload, in which the battery fits too.
        let [_, width, height] = payload.size;
        let filled = self.models.power.battery_volume(&design.power.battery) / (width * height);
        let half_battery = larger(filled, T::from(CELL_LENGTH)) * 0.5;
        let nose = half_battery + NOSE_LENGTH;
        let payload_front = design.wing.x - half_payload;
        let cone = larger(
            larger(body.width, body.height) * self.brief.rules.tail_cone,
            T::from(AVIONICS_LENGTH),
        );
        let rear = design.wing.x + half_payload + cone;
        let tail = design.wing.x + design.tail.arm;
        let fits = vec![
            at_least_in(Measure::Metres, "battery behind the nose", position, nose),
            at_least_in(
                Measure::Metres,
                "battery in front of the payload",
                payload_front,
                position + half_battery,
            ),
            at_least_in(Measure::Metres, "body length", body.length, rear),
            at_least_in(Measure::Metres, "tail behind the body", tail, body.length),
        ];
        Ok(Balanced {
            masses,
            calculated,
            fits,
        })
    }
}

const CRUISE_LIMITS: [&str; 4] = [
    "motor voltage in cruise",
    "motor current in cruise",
    "battery current in cruise",
    "propeller tip speed in cruise",
];
const CLIMB_LIMITS: [&str; 4] = [
    "motor voltage in the climb",
    "motor current in the climb",
    "battery current in the climb",
    "propeller tip speed in the climb",
];

/// `value` may be at most `limit`, which is positive. A limit that can pass through
/// zero would turn the requirement around.
fn at_most<T: Scalar>(name: &'static str, value: T, limit: T) -> Requirement<T> {
    Requirement {
        name,
        excess: value / limit - 1.0,
        measure: Measure::Share,
    }
}

/// `value` must be at least `limit`, which is positive.
fn at_least<T: Scalar>(name: &'static str, value: T, limit: T) -> Requirement<T> {
    Requirement {
        name,
        excess: -value / limit + 1.0,
        measure: Measure::Share,
    }
}

/// For limits that can be zero or less, which have no share to miss them by.
fn at_least_in<T: Scalar>(
    measure: Measure,
    name: &'static str,
    value: T,
    limit: T,
) -> Requirement<T> {
    Requirement {
        name,
        excess: limit - value,
        measure,
    }
}
