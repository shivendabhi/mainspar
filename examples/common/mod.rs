//! The mission of the examples and the unit tests. 2 kg over 100 km in an hour, against a wind of 5 m/s.

use mainspar::aero::{Aerodynamics, Airfoil, Grid};
use mainspar::corrections::Corrections;
use mainspar::goal::Goal;
use mainspar::material::Properties;
use mainspar::mission::{Mission, Payload, Rules};
use mainspar::power::PowerModel;
use mainspar::sizing::{Avionics, Brief, Models, Unknowns};
use mainspar::structure::{BodyStyle, Style, TailStyle, WingStyle};

pub fn brief() -> Brief {
    Brief {
        mission: Mission {
            payload: Payload {
                mass: 2.0,
                size: [0.3, 0.12, 0.12],
            },
            distance: 100e3,
            time_limit: 3600.0,
            headwind: 5.0,
            stall_speed: 12.0,
            climb_rate: 2.0,
            climb_height: 120.0,
            altitude: 0.0,
            temperature: 288.15,
            battery_reserve: 0.2,
            max_takeoff_mass: None,
            max_wing_span: None,
        },
        goal: Goal::Lightest,
        rules: Rules::default(),
        style: Style {
            wing: WingStyle::Shell,
            tail: TailStyle::Shell,
            body: BodyStyle::Shell,
            landing_gear: false,
        },
        airfoil: Airfoil::generic(),
        properties: Properties::standard(),
        avionics: Avionics {
            mass: 0.35,
            power: 10.0,
            flap_mass: 0.08,
        },
        battery_voltage: 25.2,
        fixed: Unknowns::default(),
        corrections: Corrections::default(),
    }
}

pub fn models() -> Result<Models, Box<dyn std::error::Error>> {
    Ok(Models {
        aerodynamics: Aerodynamics::new(Grid::COARSE)?,
        power: PowerModel::new()?,
    })
}
