//! What is on board, what it weighs, and where it sits.

use crate::Scalar;
use crate::design::{Design, Lift, Motors};
use crate::loads::LoadRequirements;
use crate::mass::{Basis, MassItem, MassList, SourceId};
use crate::material::Estimate;
use crate::power::BATTERY;
use crate::sizing::geometry::{AVIONICS_LENGTH, NOSE_LENGTH};
use crate::sizing::problem::Problem;
use crate::structure::mass_list;

pub(super) struct Weighed<T> {
    /// With the known masses in place.
    pub masses: MassList<T>,
    pub calculated: MassList<T>,
    /// Where the battery balances the aircraft.
    pub battery_x: T,
}

impl Problem<'_> {
    /// Adds up the parts, and moves the battery until the centre of gravity is at
    /// `centre`.
    pub(super) fn weigh<T: Scalar>(
        &self,
        design: &Design<T>,
        loads: &LoadRequirements<T>,
        takeoff_mass: T,
        centre: T,
    ) -> Weighed<T> {
        let equipment = self.equipment(design);
        let mut calculated = mass_list(design, &self.construction, loads, takeoff_mass, &equipment);
        let mut masses = self.brief.updates.apply(calculated.clone());
        let battery_x = masses.x_that_balances(BATTERY, centre);
        masses.place(BATTERY, battery_x);
        calculated.place(BATTERY, battery_x);
        Weighed {
            masses,
            calculated,
            battery_x,
        }
    }

    /// Everything that is not airframe.
    fn equipment<T: Scalar>(&self, design: &Design<T>) -> Vec<MassItem<T>> {
        let (mission, avionics) = (&self.brief.mission, &self.brief.avionics);
        let at = |x: T| [x, T::from(0.0), T::from(0.0)];
        let wing_x = design.wing.x;
        let motors = at(match self.concept.motors {
            Motors::One => T::from(0.5 * NOSE_LENGTH),
            // In front of the wing.
            Motors::Two => wing_x - design.wing.surface.root_chord * 0.4,
        });
        let behind_payload = wing_x + (0.5 * mission.payload.size[0] + 0.5 * AVIONICS_LENGTH);
        let given = |name: &'static str, mass: f64, position| MassItem {
            name: name.into(),
            mass: T::from(mass),
            position,
            basis: Basis::Sourced(SourceId("your brief".to_owned())),
        };

        // The battery starts with the motors, and `weigh` moves it.
        let mut equipment =
            self.models
                .power
                .mass_items(&design.power, self.concept.motors, motors);
        if self.concept.motors == Motors::Two {
            let both = design.power.motor.mass * 2.0;
            equipment.push(allowance("motor pods", both, &self.pod_share, motors));
        }
        equipment.push(given("payload", mission.payload.mass, at(wing_x)));
        equipment.push(given("avionics", avionics.mass, at(behind_payload)));
        if self.concept.lift == Lift::Flapped {
            let servos = T::from(avionics.flap_mass);
            equipment.push(allowance(
                "flap servos",
                servos,
                &self.flap_hardware,
                at(wing_x),
            ));
        }
        equipment
    }
}

/// A part that weighs `share` of what it belongs to.
fn allowance<T: Scalar>(
    name: &'static str,
    of: T,
    share: &Estimate,
    position: [T; 3],
) -> MassItem<T> {
    MassItem {
        name: name.into(),
        mass: of * share.value,
        position,
        basis: Basis::Assumed {
            low: of.re() * share.low,
            high: of.re() * share.high,
        },
    }
}
