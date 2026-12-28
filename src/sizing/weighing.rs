//! What is on board, what it weighs, and where it sits.

use crate::Scalar;
use crate::corrections::correct_masses;
use crate::design::{Design, Lift, Motors};
use crate::loads::LoadRequirements;
use crate::mass::{Basis, MassItem, MassList, SourceId};
use crate::power::BATTERY;
use crate::sizing::geometry::{AVIONICS_LENGTH, NOSE_LENGTH};
use crate::sizing::problem::Problem;
use crate::structure::mass_list;

impl Problem<'_> {
    /// Every part, and where the battery sits so that the centre of gravity is at `centre`.
    /// `x` is what the corrections of the masses depend on.
    pub(super) fn weigh<T: Scalar>(
        &self,
        design: &Design<T>,
        payload_mass: T,
        loads: &LoadRequirements<T>,
        takeoff_mass: T,
        centre: T,
        x: &[T],
    ) -> (MassList<T>, T) {
        let equipment = self.equipment(design, payload_mass);
        let mut masses = mass_list(design, &self.construction, loads, takeoff_mass, &equipment);
        correct_masses(&self.corrections, &mut masses, x);
        let battery_x = masses.x_that_balances(BATTERY, centre);
        masses.place(BATTERY, battery_x);
        (masses, battery_x)
    }

    /// Everything that is not airframe.
    fn equipment<T: Scalar>(&self, design: &Design<T>, payload_mass: T) -> Vec<MassItem<T>> {
        let (mission, avionics) = (&self.brief.mission, &self.brief.avionics);
        let at = |x: T| [x, T::from(0.0), T::from(0.0)];
        let wing_x = design.wing.x;
        let motors = at(match self.concept.motors {
            Motors::One => T::from(0.5 * NOSE_LENGTH),
            // In front of the wing.
            Motors::Two => wing_x - design.wing.surface.root_chord * 0.4,
        });
        let behind_payload = wing_x + (0.5 * mission.payload.size[0] + 0.5 * AVIONICS_LENGTH);
        let given = |name: &'static str, mass: T, position| MassItem {
            name: name.into(),
            mass,
            position,
            basis: Basis::Sourced(SourceId("your brief".to_owned())),
        };

        // The battery starts with the motors, and `weigh` moves it.
        let mut equipment =
            self.models
                .power
                .mass_items(&design.power, self.concept.motors, motors);
        match self.concept.motors {
            Motors::One => {}
            Motors::Two => {
                let mass = design.power.motor.mass * self.concept.motors.count() * self.pod_share;
                equipment.push(MassItem::calculated("motor pods", mass, motors));
            }
        }
        equipment.push(given("payload", payload_mass, at(wing_x)));
        equipment.push(given(
            "avionics",
            T::from(avionics.mass),
            at(behind_payload),
        ));
        match self.concept.lift {
            Lift::Plain => {}
            Lift::Flapped => {
                let mass = T::from(avionics.flap_mass) * self.flap_hardware;
                equipment.push(MassItem::calculated("flap servos", mass, at(wing_x)));
            }
        }
        equipment
    }
}
