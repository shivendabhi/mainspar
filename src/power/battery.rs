//! A lithium-ion pack with a constant open voltage and internal resistance.

use crate::Scalar;
use crate::design::Battery;

pub(super) const SECONDS_PER_HOUR: f64 = 3600.0;

#[derive(Debug, Clone, Copy)]
pub(super) struct Pack {
    /// Nominal voltage divided by the voltage of the full pack.
    pub open_voltage_share: f64,
    /// Resistance times mass, divided by the square of the nominal voltage.
    pub resistance_factor: f64,
    /// Joules for each kilogram of pack, at the nominal voltage.
    pub energy_per_mass: f64,
    /// Greatest continuous current divided by the capacity, per hour.
    pub discharge_rate: f64,
    /// Mass divided by the volume of the box around the pack.
    pub density: f64,
}

/// A pack that delivers a given power.
pub(super) struct Drawn<T> {
    pub current: T,
    /// Voltage at the terminals.
    pub voltage: T,
    pub open_voltage: T,
    pub greatest_current: T,
}

impl Pack {
    pub fn stored_energy<T: Scalar>(&self, battery: &Battery<T>) -> T {
        battery.mass * self.energy_per_mass
    }

    pub fn volume<T: Scalar>(&self, battery: &Battery<T>) -> T {
        battery.mass / self.density
    }

    /// Current for a power at the terminals.
    ///
    /// No current can deliver more than `V^2 / (4 R)`. Close to that power and
    /// above it, the current goes on along its tangent, so that a solver that
    /// tries such a point still gets a number. The greatest current is far below.
    pub fn deliver<T: Scalar>(&self, battery: &Battery<T>, power: T) -> Drawn<T> {
        /// The tangent starts at this share of the greatest power.
        const TANGENT_FROM: f64 = 0.96;
        let open = battery.voltage * self.open_voltage_share;
        let resistance = open * open * self.resistance_factor / battery.mass;
        let share = power * resistance * 4.0 / (open * open);
        let current = if share.re() < TANGENT_FROM {
            power * 2.0 / (open * ((-share + 1.0).sqrt() + 1.0))
        } else {
            let root = (1.0 - TANGENT_FROM).sqrt();
            let part = (share - TANGENT_FROM) / (2.0 * root) + (1.0 - root);
            part * open / (resistance * 2.0)
        };
        let capacity = battery.mass * (self.energy_per_mass / SECONDS_PER_HOUR) / open;
        Drawn {
            current,
            voltage: power / current,
            open_voltage: open,
            greatest_current: capacity * self.discharge_rate,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PACK: Pack = Pack {
        open_voltage_share: 0.857,
        resistance_factor: 1e-4,
        energy_per_mass: 9e5,
        discharge_rate: 5.0,
        density: 2000.0,
    };

    #[test]
    fn current_solves_the_circuit() {
        let battery: Battery<f64> = Battery {
            mass: 0.5,
            voltage: 16.8,
        };
        let open = 16.8 * 0.857;
        let resistance = open * open * 1e-4 / 0.5;
        let drawn = PACK.deliver(&battery, 200.0);
        let terminal = open - drawn.current * resistance;
        assert!((terminal * drawn.current - 200.0).abs() < 1e-9);
        assert!((drawn.voltage - terminal).abs() < 1e-9);

        // Where the tangent starts, the current and its slope do not jump.
        let greatest = open * open / (4.0 * resistance);
        let at = |power: f64| -> (f64, f64) {
            num_dual::first_derivative(
                |power| {
                    let battery = Battery {
                        mass: 0.5.into(),
                        voltage: 16.8.into(),
                    };
                    PACK.deliver(&battery, power).current
                },
                power,
            )
        };
        let (below, slope_below) = at(greatest * (0.96 - 1e-9));
        let (above, slope_above) = at(greatest * (0.96 + 1e-9));
        assert!((above - below).abs() < 1e-6);
        assert!((slope_above / slope_below - 1.0).abs() < 1e-6);
        assert!(PACK.deliver(&battery, 2.0 * greatest).current.is_finite());
    }
}
