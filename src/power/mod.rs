//! Thrust, current, and energy use of the propellers, motors, speed controllers,
//! and battery at one flight condition.
//!
//! Everything follows directly from the shaft speed. Torque gives the motor
//! current, current gives voltage, and power gives the battery current. The
//! limits of the parts come back as numbers, for an optimizer to respect.
//!
//! The fitted constants are in `data/power.toml`.

mod battery;
mod blade;
mod motor;
mod polar;

use serde::Deserialize;
use thiserror::Error;

pub use blade::{BladeGeometry, Station};

use crate::Scalar;
use crate::aero::{AeroError, Air};
use crate::design::{Battery, Motors, Power};
use crate::mass::{Basis, MassItem, PartName};
use crate::material::{Bound, Properties, PropertyError};
use battery::Pack;
use blade::Twist;
use motor::MotorFits;
use polar::Polar;

const JOULES_PER_WATT_HOUR: f64 = 3600.0;

#[derive(Debug, Clone, PartialEq, Error)]
pub enum PowerError {
    #[error("the blade airfoil table could not be made: {0}")]
    Airfoil(#[from] AeroError),
    #[error("data/power.toml: {0}")]
    Constants(#[from] PropertyError),
    #[error("data/propellers.toml: {0}")]
    Blade(#[from] toml::de::Error),
    #[error("the airspeed must be zero or more, and the shaft speed above zero")]
    Speed,
    #[error(
        "no flow angle fits a blade strip at an airspeed of {airspeed:.1} m/s and a \
         shaft speed of {shaft_speed:.0} rad/s"
    )]
    NoFlowAngle { airspeed: f64, shaft_speed: f64 },
    #[error(
        "strips that make {share:.2} of the thrust are outside the range of the airfoil \
         table, at an airspeed of {airspeed:.1} m/s and a shaft speed of {shaft_speed:.0} rad/s"
    )]
    OutsidePolar {
        share: f64,
        airspeed: f64,
        shaft_speed: f64,
    },
}

/// Thrust and shaft torque of one propeller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rotor<T> {
    pub thrust: T,
    pub torque: T,
}

/// The power system at one airspeed and shaft speed.
///
/// Thrust, powers, and losses are totals over all motors. Torque, motor current,
/// and motor voltage are those of one motor, and all motors are alike.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OperatingPoint<T> {
    pub thrust: T,
    pub shaft_torque: T,
    pub motor_current: T,
    /// The speed controller cannot give more than `battery_voltage`.
    pub motor_voltage: T,
    pub greatest_motor_current: T,
    pub battery_current: T,
    /// Voltage at the battery terminals under this load.
    pub battery_voltage: T,
    pub greatest_battery_current: T,
    /// Power that leaves the battery terminals.
    pub battery_power: T,
    /// Power that leaves the stored energy. Take this from the stored energy.
    pub chemical_power: T,
    pub losses: Losses<T>,
}

/// `chemical_power` is `thrust * airspeed` plus these four.
///
/// They hold for a motor that drives its propeller. At an airspeed so high that
/// the propeller drives the motor, the controller loss turns negative.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Losses<T> {
    pub propeller: T,
    pub motor: T,
    pub controller: T,
    pub battery: T,
}

impl<T: Scalar> Losses<T> {
    pub fn total(&self) -> T {
        self.propeller + self.motor + self.controller + self.battery
    }
}

/// Where the parts of the power system are, as in [`crate::design`]. For two
/// motors, give the point midway between the two.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Places<T> {
    pub motors: [T; 3],
    pub propellers: [T; 3],
    pub controllers: [T; 3],
    pub battery: [T; 3],
}

/// A value `coefficient * x^exponent`, with the range of the coefficient.
#[derive(Debug, Clone, Copy)]
struct PowerLaw {
    coefficient: f64,
    low: f64,
    high: f64,
    exponent: f64,
}

impl PowerLaw {
    fn read(constants: &Properties, group: &str) -> Result<Self, PropertyError> {
        let name = format!("{group}.coefficient");
        let end = |bound| constants.shifted(&name, bound, 1.0)?.get(&name);
        Ok(Self {
            coefficient: constants.get(&name)?,
            low: end(Bound::Low)?,
            high: end(Bound::High)?,
            exponent: constants.get(&format!("{group}.exponent"))?,
        })
    }

    fn at<T: Scalar>(&self, x: T) -> T {
        x.powf(self.exponent) * self.coefficient
    }
}

/// The power system model. Making one fills the blade airfoil table, so reuse it.
#[derive(Debug, Clone)]
pub struct PowerModel {
    constants: Properties,
    polar: Polar,
    mean_blade: BladeGeometry,
    motor: MotorFits,
    pack: Pack,
    /// Real torque divided by what the blade model gives.
    torque_factor: f64,
    controller_efficiency: f64,
    /// Kilograms for each ampere of rating, with its range.
    controller_mass: PowerLaw,
    propeller_mass: PowerLaw,
}

impl PowerModel {
    pub fn new() -> Result<Self, PowerError> {
        let constants = Properties::parse(include_str!("../../data/power.toml"))?;
        Self::with_constants(constants, Polar::new()?)
    }

    pub(crate) fn constants(&self) -> &Properties {
        &self.constants
    }

    /// The same model with one constant a `share` of the way to an end of its range.
    pub(crate) fn shifted(&self, name: &str, bound: Bound, share: f64) -> Result<Self, PowerError> {
        Self::with_constants(
            self.constants.shifted(name, bound, share)?,
            self.polar.clone(),
        )
    }

    fn with_constants(constants: Properties, polar: Polar) -> Result<Self, PowerError> {
        let get = |name: &str| constants.get(name);
        Ok(Self {
            polar,
            mean_blade: mean_blade()?,
            motor: MotorFits {
                motor_constant: PowerLaw::read(&constants, "motor_constant")?,
                no_load_torque: PowerLaw::read(&constants, "no_load_torque")?,
                greatest_torque: PowerLaw::read(&constants, "greatest_torque")?,
            },
            pack: Pack {
                open_voltage_share: get("battery.open_voltage_share")?,
                resistance_factor: get("battery.resistance_factor")?,
                energy_per_mass: get("battery.energy_per_mass")? * JOULES_PER_WATT_HOUR,
                discharge_rate: get("battery.discharge_rate")?,
                density: get("battery.density")?,
            },
            torque_factor: get("propeller.torque")?,
            controller_efficiency: get("controller.efficiency")?,
            controller_mass: PowerLaw::read(&constants, "controller_mass")?,
            propeller_mass: PowerLaw::read(&constants, "propeller_mass")?,
            constants,
        })
    }

    /// One propeller with a measured blade shape, for comparison with tests.
    /// `shaft_speed` is in radians per second.
    pub fn propeller<T: Scalar>(
        &self,
        geometry: &BladeGeometry,
        diameter: T,
        air: Air,
        airspeed: T,
        shaft_speed: T,
    ) -> Result<Rotor<T>, PowerError> {
        self.rotor(
            geometry,
            Twist::Measured,
            diameter,
            air,
            airspeed,
            shaft_speed,
        )
    }

    /// `shaft_speed` is in radians per second.
    pub fn operate<T: Scalar>(
        &self,
        power: &Power<T>,
        motors: Motors,
        air: Air,
        airspeed: T,
        shaft_speed: T,
    ) -> Result<OperatingPoint<T>, PowerError> {
        let propeller = &power.propeller;
        let mut rotor = self.rotor(
            &self.mean_blade,
            Twist::ConstantPitch(propeller.pitch / propeller.diameter),
            propeller.diameter,
            air,
            airspeed,
            shaft_speed,
        )?;
        rotor.torque *= self.torque_factor;
        let count = motors.count();
        let motor = self.motor.run(&power.motor, rotor.torque, shaft_speed);
        let into_motors = motor.voltage * motor.current * count;
        let battery_power = into_motors / self.controller_efficiency;
        let battery = self.pack.deliver(&power.battery, battery_power);
        let thrust = rotor.thrust * count;
        let chemical_power = battery.open_voltage * battery.current;
        Ok(OperatingPoint {
            thrust,
            shaft_torque: rotor.torque,
            motor_current: motor.current,
            motor_voltage: motor.voltage,
            greatest_motor_current: motor.greatest_current,
            battery_current: battery.current,
            battery_voltage: battery.voltage,
            greatest_battery_current: battery.greatest_current,
            battery_power,
            chemical_power,
            losses: Losses {
                propeller: rotor.torque * shaft_speed * count - thrust * airspeed,
                motor: motor.loss * count,
                controller: battery_power - into_motors,
                battery: chemical_power - battery_power,
            },
        })
    }

    /// The lines of the mass list, named `motors`, `propellers`,
    /// `speed controllers`, and `battery`. Each controller is rated for the
    /// greatest current of its motor.
    pub fn mass_items<T: Scalar>(
        &self,
        power: &Power<T>,
        motors: Motors,
        places: &Places<T>,
    ) -> Vec<MassItem<T>> {
        let count = motors.count();
        let item = |name: &'static str, mass: T, position, basis| MassItem {
            name: PartName::from(name),
            mass,
            position,
            basis,
        };
        let estimated = |name, law: &PowerLaw, x: T, position| {
            let mass = law.at(x) * count;
            let basis = Basis::Assumed {
                low: mass.re() * law.low / law.coefficient,
                high: mass.re() * law.high / law.coefficient,
            };
            item(name, mass, position, basis)
        };
        vec![
            item(
                "motors",
                power.motor.mass * count,
                places.motors,
                Basis::Calculated,
            ),
            estimated(
                "propellers",
                &self.propeller_mass,
                power.propeller.diameter,
                places.propellers,
            ),
            estimated(
                "speed controllers",
                &self.controller_mass,
                self.motor.greatest_current(&power.motor),
                places.controllers,
            ),
            item(
                "battery",
                power.battery.mass,
                places.battery,
                Basis::Calculated,
            ),
        ]
    }

    /// Energy in joules of the full battery. How much stays in it at landing is up to the mission.
    pub fn stored_energy<T: Scalar>(&self, battery: &Battery<T>) -> T {
        self.pack.stored_energy(battery)
    }

    /// Volume of the box around the battery, in cubic metres.
    pub fn battery_volume<T: Scalar>(&self, battery: &Battery<T>) -> T {
        self.pack.volume(battery)
    }

    fn rotor<T: Scalar>(
        &self,
        geometry: &BladeGeometry,
        twist: Twist<T>,
        diameter: T,
        air: Air,
        airspeed: T,
        shaft_speed: T,
    ) -> Result<Rotor<T>, PowerError> {
        if !(airspeed.re() >= 0.0 && shaft_speed.re() > 0.0) {
            return Err(PowerError::Speed);
        }
        let (thrust, torque) = blade::loads(
            &self.polar,
            geometry,
            twist,
            diameter,
            air,
            airspeed,
            shaft_speed,
        )?;
        Ok(Rotor { thrust, torque })
    }
}

/// The chord that sizing uses. Its twist comes from the pitch.
fn mean_blade() -> Result<BladeGeometry, toml::de::Error> {
    #[derive(Deserialize)]
    struct File {
        mean_blade: Table,
    }
    #[derive(Deserialize)]
    struct Table {
        stations: Vec<[f64; 2]>,
    }
    let file: File = toml::from_str(include_str!("../../data/propellers.toml"))?;
    Ok(BladeGeometry {
        stations: file
            .mean_blade
            .stations
            .into_iter()
            .map(|[radius, chord]| Station {
                radius,
                chord,
                twist: 0.0,
            })
            .collect(),
    })
}
