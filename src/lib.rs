//! Sizes small battery aircraft for a mission.
//!
//! A [`Brief`](sizing::Brief) describes the mission, the way you build, and what counts as
//! best. A [`Concept`](design::Concept) is one kind of aircraft, such as one motor and a
//! wing with flaps. With both, you can ask different questions:
//!
//! - [`sizing::size`] finds the best aircraft of one concept, and [`sizing::sweep`] does so
//!   for a list of briefs.
//! - [`sizing::evaluate`] works out what an aircraft of given dimensions does.
//! - [`steps::walk`] arrives at an aircraft one decision at a time, and keeps a record.
//! - [`study::compare`] ranks several concepts, with a 90% range for each.
//! - [`study::airfoils`] ranks airfoils for one concept, and [`study::custom_airfoil`] changes
//!   one a little.
//! - [`parts::build`] turns the wing into parts, and writes them to a CAD file.
//!   [`parts::SurfaceParts::tail`] does the parts of the tail.
//! - [`study::sensitivities`] tells how much each input matters.
//! - [`corrections::refine`] corrects the models with better numbers for a design.
//!
//! All quantities are in SI units, and angles are in radians.
//!
//! ```no_run
//! use mainspar::aero::{Aerodynamics, Airfoil, Grid};
//! use mainspar::corrections::Corrections;
//! use mainspar::design::Concept;
//! use mainspar::goal::Goal;
//! use mainspar::material::Properties;
//! use mainspar::mission::{Mission, Payload, Rules};
//! use mainspar::power::PowerModel;
//! use mainspar::sizing::{Avionics, Brief, Models, Outcome, Unknowns, size};
//! use mainspar::structure::{BodyStyle, Style, TailStyle, WingStyle};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let brief = Brief {
//!     mission: Mission {
//!         payload: Payload {
//!             mass: 2.0,
//!             size: [0.3, 0.12, 0.12],
//!         },
//!         distance: 100e3,
//!         time_limit: 3600.0,
//!         headwind: 5.0,
//!         stall_speed: 12.0,
//!         climb_rate: 2.0,
//!         climb_height: 120.0,
//!         altitude: 0.0,
//!         temperature: 288.15,
//!         battery_reserve: 0.2,
//!         max_takeoff_mass: None,
//!         max_wing_span: None,
//!     },
//!     goal: Goal::Lightest,
//!     rules: Rules::default(),
//!     style: Style {
//!         wing: WingStyle::Shell,
//!         tail: TailStyle::Shell,
//!         body: BodyStyle::Shell,
//!         landing_gear: false,
//!     },
//!     airfoil: Airfoil::generic(),
//!     properties: Properties::standard(),
//!     avionics: Avionics {
//!         mass: 0.35,
//!         power: 10.0,
//!         flap_mass: 0.08,
//!     },
//!     battery_voltage: 25.2,
//!     fixed: Unknowns::default(),
//!     corrections: Corrections::default(),
//! };
//! let models = Models {
//!     aerodynamics: Aerodynamics::new(Grid::COARSE)?,
//!     power: PowerModel::new()?,
//! };
//! match size(&brief, Concept::default(), &models, 16)? {
//!     Outcome::Solved(aircraft) => println!("{:.2} kg", aircraft.masses.total()),
//!     Outcome::DoesNotClose { limiting } => println!("does not fly: {limiting:?}"),
//! }
//! # Ok(())
//! # }
//! ```

pub mod aero;
pub mod corrections;
pub mod design;
#[cfg(test)]
mod fixtures;
pub mod goal;
pub mod loads;
pub mod mass;
pub mod material;
pub mod mission;
mod optimize;
mod parallel;
pub mod parts;
pub mod power;
pub mod sizing;
pub mod steps;
pub mod structure;
pub mod study;

// The unit tests share a file with the examples, which use the crate by its name.
#[cfg(test)]
extern crate self as mainspar;

use num_dual::DualNum;

/// `f64` for values, or a dual number for values with gradients.
pub trait Scalar: DualNum<Primitive = f64> + Copy {}

impl<T: DualNum<Primitive = f64> + Copy> Scalar for T {}
