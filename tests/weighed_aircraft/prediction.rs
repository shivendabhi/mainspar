//! Predicts the mass of one published aircraft from its outer dimensions, build
//! style, and loads.

use mainspar::mass::{Basis, MassItem, MassList, SourceId};
use mainspar::material::{Estimate, Properties, PropertyError};
use mainspar::structure::{BodyStyle, Style, mass_list, mass_range};

use crate::record::Airframe;

/// The mass list at the takeoff mass that it adds up to.
pub fn weigh(airframe: &Airframe, properties: &Properties) -> Result<MassList<f64>, PropertyError> {
    let style = Style {
        wing: airframe.style.wing,
        tail: airframe.style.tail,
        // The caller must leave the body out of any comparison when it has no style.
        body: airframe.style.body.unwrap_or(BodyStyle::Shell),
        landing_gear: airframe.style.landing_gear,
    };
    let construction = style.construction(properties)?;
    let (design, requirements) = (
        airframe.design(construction.wing.stock_skin()),
        airframe.requirements(),
    );
    let equipment = [MassItem {
        name: "equipment".into(),
        mass: airframe.mass.equipment,
        position: [0.0; 3],
        basis: Basis::Sourced(SourceId("airframe.toml".to_owned())),
    }];
    let at = |takeoff_mass| {
        mass_list(
            &design,
            &construction,
            &requirements,
            takeoff_mass,
            &equipment,
        )
    };
    if let Some(takeoff_mass) = airframe.mass.takeoff {
        return Ok(at(takeoff_mass));
    }
    let mut takeoff_mass = 5.0;
    for _ in 0..100 {
        let list = at(takeoff_mass);
        let next = list.total() + airframe.mass.payload;
        if (next - takeoff_mass).abs() < 1e-9 {
            return Ok(list);
        }
        takeoff_mass = next;
    }
    panic!("the takeoff mass did not settle");
}

pub fn predict(airframe: &Airframe) -> (MassList<f64>, Estimate) {
    mass_range(&Properties::standard(), |properties| {
        weigh(airframe, properties)
    })
    .unwrap()
}

/// The parts that records measure separately.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    Wing,
    Tail,
    Body,
    Boom,
    LandingGear,
    Equipment,
}

impl Part {
    pub fn of(item: &MassItem<f64>) -> Self {
        match item.name.0.as_ref() {
            name if name.starts_with("wing ") => Self::Wing,
            name if name.contains("tail ") => Self::Tail,
            name if name.starts_with("body ") => Self::Body,
            "boom" => Self::Boom,
            "landing gear" => Self::LandingGear,
            "equipment" => Self::Equipment,
            name => panic!("`{name}` belongs to no part"),
        }
    }

    pub fn mass(self, list: &MassList<f64>) -> f64 {
        list.items
            .iter()
            .filter(|item| Self::of(item) == self)
            .map(|item| item.mass)
            .sum()
    }
}
