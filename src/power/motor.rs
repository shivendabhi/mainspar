//! The circuit of one brushless motor, with constants that follow from its mass.

use crate::Scalar;
use crate::design::Motor;
use crate::power::PowerLaw;

#[derive(Debug, Clone, Copy)]
pub(super) struct MotorFits {
    /// Torque constant divided by the root of the resistance, against mass.
    pub motor_constant: PowerLaw,
    /// Shaft torque lost with no load, against mass.
    pub no_load_torque: PowerLaw,
    /// Greatest continuous current times the torque constant, against mass.
    pub greatest_torque: PowerLaw,
}

/// One motor that turns at a given speed against a given torque.
pub(super) struct Running<T> {
    pub current: T,
    pub voltage: T,
    /// Heat in the windings, and the no-load torque times the speed.
    pub loss: T,
    pub greatest_current: T,
}

impl MotorFits {
    pub fn greatest_current<T: Scalar>(&self, motor: &Motor<T>) -> T {
        self.greatest_torque.at(motor.mass) / motor.torque_constant
    }

    pub fn run<T: Scalar>(&self, motor: &Motor<T>, torque: T, shaft_speed: T) -> Running<T> {
        let constant = motor.torque_constant;
        let resistance = (constant / self.motor_constant.at(motor.mass)).powi(2);
        let no_load_current = self.no_load_torque.at(motor.mass) / constant;
        let current = torque / constant + no_load_current;
        Running {
            current,
            voltage: constant * shaft_speed + current * resistance,
            loss: current * current * resistance + constant * no_load_current * shaft_speed,
            greatest_current: self.greatest_current(motor),
        }
    }
}
