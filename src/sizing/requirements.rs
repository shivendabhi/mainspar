//! Everything that an aircraft must meet, in one list.

use crate::Scalar;
use crate::design::{Design, Motors};
use crate::loads::{GRAVITY, LoadRequirements, larger, smaller};
use crate::power::OperatingPoint;
use crate::sizing::geometry::NOSE_LENGTH;
use crate::sizing::problem::Problem;
use crate::sizing::{Performance, Unknowns};
use crate::structure::{WingFlex, boom_slope, sized_body};
use serde::Serialize;

/// Length of the box of the battery, which is as wide and as high as the payload and fills the
/// space around it. It is at least as long as one cell.
pub(crate) fn battery_length<T: Scalar>(volume: T, [_, width, height]: [f64; 3]) -> T {
    /// The common round cells are 65 to 70 mm long.
    const CELL_LENGTH: f64 = 0.07;
    larger(volume / (width * height), T::from(CELL_LENGTH))
}

/// One requirement of a sized aircraft.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Requirement<T> {
    pub name: &'static str,
    pub kind: Kind,
    /// How far the aircraft misses the requirement. Zero or less meets it, and zero means
    /// that the requirement holds the design back.
    pub excess: T,
    pub measure: Measure,
}

/// Where a requirement comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Kind {
    /// The mission asks for it.
    Demand,
    /// A law of physics that every design meets exactly, and that nobody can relax.
    Balance,
    /// The size of a part, or a design rule.
    Limit,
}

/// What the excess of a requirement is measured in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Measure {
    /// A share of the limit.
    Share,
    Metres,
    /// The mean chord of the wing.
    Chords,
}

impl Requirement<f64> {
    /// Whether the design has no room left in this requirement.
    pub fn is_tight(&self) -> bool {
        self.excess > -1e-4
    }
}

impl<T> Requirement<T> {
    fn of(self, kind: Kind) -> Self {
        Self { kind, ..self }
    }
}

/// `value` may be at most `limit`, which is positive. A limit that can pass through zero
/// would turn the requirement around.
fn at_most<T: Scalar>(
    name: &'static str,
    value: impl Into<T>,
    limit: impl Into<T>,
) -> Requirement<T> {
    Requirement {
        name,
        kind: Kind::Limit,
        excess: value.into() / limit.into() - 1.0,
        measure: Measure::Share,
    }
}

/// `value` must be at least `limit`, which is positive.
fn at_least<T: Scalar>(name: &'static str, value: T, limit: impl Into<T>) -> Requirement<T> {
    Requirement {
        name,
        kind: Kind::Limit,
        excess: -value / limit.into() + 1.0,
        measure: Measure::Share,
    }
}

/// For limits that can be zero or less, which have no share to miss them by.
fn at_least_in<T: Scalar>(
    measure: Measure,
    name: &'static str,
    value: T,
    limit: impl Into<T>,
) -> Requirement<T> {
    Requirement {
        name,
        kind: Kind::Limit,
        excess: limit.into() - value,
        measure,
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

impl Problem<'_> {
    /// `parts_mass` is the sum of the mass list, and `battery_x` is where the battery sits.
    pub(super) fn requirements<T: Scalar>(
        &self,
        design: &Design<T>,
        performance: &Performance<T>,
        loads: &LoadRequirements<T>,
        unknowns: &Unknowns<T>,
        parts_mass: T,
        battery_x: T,
    ) -> Vec<Requirement<T>> {
        let (mission, rules) = (&self.brief.mission, &self.brief.rules);
        let &Unknowns {
            airspeed, distance, ..
        } = unknowns;
        let weight = performance.lift;
        let drag = performance.drag.total();
        let climb_force = weight * mission.climb_rate / airspeed;

        let demands = [
            at_least("stall speed", performance.stall.lift(), weight),
            at_least(
                "arrival in time",
                airspeed,
                mission.slowest_cruise(distance),
            ),
            at_least(
                "climb rate",
                performance.climb_power.thrust,
                drag + climb_force,
            ),
            at_most(
                "battery energy",
                performance.energy_used,
                performance.stored_energy * (1.0 - mission.battery_reserve),
            ),
        ];
        let mut list = demands.map(|demand| demand.of(Kind::Demand)).to_vec();
        let limits = [
            (
                "takeoff mass limit",
                performance.takeoff_mass(),
                mission.max_takeoff_mass,
            ),
            (
                "wing span limit",
                design.wing.surface.span,
                mission.max_wing_span,
            ),
        ];
        list.extend(limits.into_iter().filter_map(|(name, value, limit)| {
            Some(at_most(name, value, limit?).of(Kind::Demand))
        }));
        list.extend(self.arrangement(design, battery_x));
        list.push(at_most("takeoff mass adds up", parts_mass, weight / GRAVITY).of(Kind::Balance));
        list.push(at_least_in(
            Measure::Chords,
            "static margin",
            performance.static_margin,
            rules.static_margin,
        ));
        list.extend(self.tail_limits(design, performance, loads));
        list.extend(self.longeron_limit(design, performance, loads));
        list.push(
            at_least("thrust in cruise", performance.cruise_power.thrust, drag).of(Kind::Balance),
        );
        match self.concept.motors {
            Motors::One => {
                let sides = design.body.width + design.body.height;
                list.push(at_least(
                    "propeller around the body",
                    design.power.propeller.diameter,
                    sides * (0.5 * rules.propeller_to_body),
                ));
            }
            // The propellers are clear of the body.
            Motors::Two => {}
        }
        for (names, point, shaft_speed) in [
            (
                CRUISE_LIMITS,
                &performance.cruise_power,
                performance.cruise_shaft_speed,
            ),
            (
                CLIMB_LIMITS,
                &performance.climb_power,
                performance.climb_shaft_speed,
            ),
        ] {
            list.extend(self.power_limits(names, design, point, shaft_speed));
        }
        // The aircraft covers distance while it climbs, and must not arrive before the top.
        let ground_speed = airspeed - mission.headwind;
        list.push(at_most(
            "climb before arrival",
            ground_speed * mission.climb_time(),
            distance,
        ));
        list.push(at_most("headwind", mission.headwind, airspeed));
        list.push(at_least(
            "cruise above the stall",
            airspeed,
            self.brief.lowest_airspeed(),
        ));
        list
    }

    /// From front to rear, the body holds the battery, payload, and avionics.
    fn arrangement<T: Scalar>(&self, design: &Design<T>, battery_x: T) -> [Requirement<T>; 6] {
        let size @ [payload_length, ..] = self.brief.mission.payload.size;
        let (body, wing_x, tail) = (&design.body, design.wing.x, &design.tail);
        let volume = self.models.power.battery_volume(&design.power.battery);
        let half_battery = battery_length(volume, size) * 0.5;
        let half_payload = 0.5 * payload_length;
        let chord = tail.surface.root_chord;
        let chord = tail.fin.map_or(chord, |fin| larger(chord, fin.root_chord));
        // From the quarter chord of the wing.
        let tail_front = tail.arm - chord * 0.25;
        let metres = |name, value, limit| at_least_in(Measure::Metres, name, value, limit);
        [
            metres(
                "battery behind the nose",
                battery_x,
                half_battery + NOSE_LENGTH,
            ),
            metres(
                "battery in front of the payload",
                wing_x - half_payload,
                battery_x + half_battery,
            ),
            metres(
                "body length",
                body.length,
                wing_x + half_payload + body.cone.length,
            ),
            metres("tail behind the body", wing_x + tail_front, body.length),
            // The lattice gives a false thrust to surfaces above each other, and to a tail that is
            // wider than the wing.
            metres(
                "tail behind the wing",
                tail_front,
                design.wing.surface.root_chord * 0.75,
            ),
            at_most("tail span", tail.surface.span, design.wing.surface.span),
        ]
    }

    /// How stiff the wing must be against twist.
    pub(super) fn twist_limits<T: Scalar>(
        &self,
        flex: &WingFlex<T>,
        highest_airspeed: T,
    ) -> [Requirement<T>; 2] {
        let rules = &self.brief.rules;
        // The air can turn the tips either way.
        let twist = larger(flex.fastest_tip_twist, -flex.fastest_tip_twist);
        let twist_off = highest_airspeed * rules.twist_off_margin;
        [
            at_most("wing twist", twist, rules.wing_twist),
            at_least("twist-off speed", flex.twist_off_airspeed, twist_off),
        ]
    }

    /// What the tail and its boom must be able to do.
    fn tail_limits<T: Scalar>(
        &self,
        design: &Design<T>,
        performance: &Performance<T>,
        loads: &LoadRequirements<T>,
    ) -> [Requirement<T>; 4] {
        let (mission, rules) = (&self.brief.mission, &self.brief.rules);
        let (tail, wing) = (&design.tail, &design.wing.surface);
        let volume = tail.level_area() * tail.arm / (wing.area() * wing.mean_chord());
        let slope = boom_slope(
            design,
            &self.construction,
            loads,
            performance.takeoff_mass(),
        );
        let pressure = 0.5 * mission.air().density * mission.stall_speed.powi(2);
        let greatest_lift = tail.lifting_area() * (pressure * rules.tail_max_lift);
        let lift = performance.stall.tail_lift;
        [
            at_least("tail size", volume, rules.tail_volume),
            at_most("boom stiffness", slope, rules.boom_slope),
            at_most("tail lift at the stall", lift, greatest_lift),
            at_most("tail download at the stall", -lift, greatest_lift),
        ]
    }

    /// The longerons of a wood frame need room next to the payload. At both ends of the body, they
    /// also need space between them for the posts.
    fn longeron_limit<T: Scalar>(
        &self,
        design: &Design<T>,
        performance: &Performance<T>,
        loads: &LoadRequirements<T>,
    ) -> Option<Requirement<T>> {
        /// Length of the shortest post between two longerons.
        const SHORTEST_POST: f64 = 0.005;
        let mass = performance.takeoff_mass();
        let (sizes, _) = sized_body(design, &self.construction, loads, mass);
        let pair = sizes.truss?.longeron_area.sqrt() * 2.0;
        let body = &design.body;
        let [_, width, height] = self.brief.mission.payload.size;
        let end = smaller(body.width, body.height) * smaller(body.nose.end, body.cone.end);
        let beside = larger(body.width - width, body.height - height);
        Some(at_least_in(
            Measure::Metres,
            "longerons in the body",
            smaller(end - SHORTEST_POST, beside),
            pair,
        ))
    }

    /// The limits of the motor, battery, and propeller at one shaft speed.
    fn power_limits<T: Scalar>(
        &self,
        [voltage, current, battery_current, tip_speed]: [&'static str; 4],
        design: &Design<T>,
        point: &OperatingPoint<T>,
        shaft_speed: T,
    ) -> [Requirement<T>; 4] {
        [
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
                self.brief.rules.tip_speed,
            ),
        ]
    }
}
