//! The mission and the airfoils that the unit tests share.

use std::f64::consts::PI;

use bora::Point2;

use crate::aero::{Aerodynamics, Airfoil, Grid};
use crate::corrections::Corrections;
use crate::goal::Goal;
use crate::material::Properties;
use crate::mission::{Mission, Payload, Rules};
use crate::power::PowerModel;
use crate::sizing::{Avionics, Brief, Models, Unknowns};
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};

/// 2 kg over 100 km in an hour, against a wind of 5 m/s.
pub(crate) fn brief() -> Brief {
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

pub(crate) fn models() -> Models {
    Models {
        aerodynamics: Aerodynamics::new(Grid::COARSE).unwrap(),
        power: PowerModel::new().unwrap(),
    }
}

/// An airfoil with the thickness of a NACA airfoil, from the trailing edge over the top. `camber`
/// gives the height of its camber line, and each side has `count` points besides the nose.
pub(crate) fn outline(count: i32, thickness: f64, camber: impl Fn(f64) -> f64) -> Vec<Point2> {
    (-count..=count)
        .map(|i| {
            let x = 0.5 * (1.0 - (f64::from(i) * PI / f64::from(count)).cos());
            let half = thickness * Airfoil::generic().half_thickness(x);
            [x, camber(x) + if i <= 0 { half } else { -half }]
        })
        .collect()
}

/// A camber line of two parabolas that meet at `peak`, as NACA airfoils have it.
pub(crate) fn two_parabolas(camber: f64, peak: f64) -> impl Fn(f64) -> f64 {
    move |x| {
        let from_peak = (x - peak) / if x < peak { peak } else { 1.0 - peak };
        camber * (1.0 - from_peak * from_peak)
    }
}
