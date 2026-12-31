//! Lift, drag, trim, stability, and stall of a [`Design`] in one flight condition.
//!
//! [`Aerodynamics::forces`] gives the lift, drag, moment, and neutral point:
//!
//! - A vortex lattice from Zephyr gives the lift, induced drag, and moment of the wing
//!   and tail. `geometry` lays out its nodes and `lattice` solves it.
//! - Each strip of the lattice then takes the drag of its airfoil at its lift, from Bora
//!   (`section`). `airfoil` holds the shape of the airfoils.
//! - The fin, body, booms, fittings, flaps, motor pods, and landing gear add drag, and the
//!   body adds a nose-up moment (`body`).
//!
//! The aircraft is in trim when [`Forces::moment_about`] its centre of gravity is zero.
//! It is stable when that centre is ahead of [`Forces::neutral_point`].
//! [`Aerodynamics::stall`] gives the greatest lift in trim (`stall`).

mod airfoil;
mod body;
mod geometry;
mod lattice;
mod outline;
mod section;
mod stall;

use serde::Serialize;
use thiserror::Error;
use zephyr_vlm::core::Vec3;

pub use airfoil::{Airfoil, Flap, Section};
pub use lattice::Grid;
pub use outline::parse_dat;
pub(crate) use section::Trial;
pub use section::{SectionFlow, Sections};
pub use stall::{Stall, WingStall};

use crate::Scalar;
use crate::design::{Body, Concept, Design, Lift, Motor, Motors, Surface, Wing};
use crate::loads::GRAVITY;
use crate::material::{Bound, Properties, PropertyError};
use geometry::sheets;
use lattice::{Flow, Lattice, drag_direction, lift_direction};

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Air {
    /// In kg/m^3.
    pub density: f64,
    /// Dynamic viscosity, in Pa s.
    pub viscosity: f64,
}

/// One steady flight condition.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Flight<T> {
    pub air: Air,
    /// In m/s.
    pub airspeed: T,
    /// Angle of attack of the wing root, in radians.
    pub angle: T,
    /// Angle of the tail to the wing root, in radians. Turning the whole tail
    /// stands for moving the elevator.
    pub tail_angle: T,
}

impl<T: Scalar> Flight<T> {
    fn dynamic_pressure(&self) -> T {
        self.airspeed * self.airspeed * 0.5 * self.air.density
    }

    fn reynolds(&self, length: T) -> T {
        self.airspeed * length * (self.air.density / self.air.viscosity)
    }
}

/// Forces on the whole aircraft, in newtons, and where its neutral point is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Forces<T> {
    pub lift: T,
    pub drag: Drag<T>,
    /// Distance of the neutral point behind the nose, in metres, with the controls
    /// held still.
    pub neutral_point: T,
    /// Nose-up moment about the nose, in newton metres.
    moment: T,
}

impl<T: Scalar> Forces<T> {
    /// Nose-up moment about a point at a distance behind the nose. An aircraft is
    /// in trim when the moment about its centre of gravity is zero.
    pub fn moment_about(&self, x: T) -> T {
        self.moment + self.lift * x
    }
}

/// Drag of the whole aircraft, in newtons.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Drag<T> {
    pub induced: T,
    /// Airfoil drag of the wing, tail, and fin.
    pub surfaces: T,
    /// Without its booms.
    pub body: T,
    pub booms: T,
    pub fittings: T,
    pub flap_gaps: T,
    /// Housings of motors on the wing.
    pub pods: T,
    pub landing_gear: T,
}

impl<T: Scalar> Drag<T> {
    pub fn total(&self) -> T {
        self.induced
            + self.surfaces
            + self.body
            + self.booms
            + self.fittings
            + self.flap_gaps
            + self.pods
            + self.landing_gear
    }

    pub(crate) fn scaled(self, factor: T) -> Self {
        Self {
            induced: self.induced * factor,
            surfaces: self.surfaces * factor,
            body: self.body * factor,
            booms: self.booms * factor,
            fittings: self.fittings * factor,
            flap_gaps: self.flap_gaps * factor,
            pods: self.pods * factor,
            landing_gear: self.landing_gear * factor,
        }
    }
}

/// The aerodynamic model. Making one loads the airfoil network, so reuse it.
#[derive(Debug, Clone)]
pub struct Aerodynamics {
    sections: Sections,
    grid: Grid,
    constants: Properties,
    factors: Factors,
}

impl Aerodynamics {
    pub fn new(grid: Grid) -> Result<Self, AeroError> {
        let constants = Properties::parse(include_str!("../../data/aerodynamics.toml"))?;
        Ok(Self {
            sections: Sections::new()?,
            grid,
            factors: Factors::read(&constants)?,
            constants,
        })
    }

    /// The forces on the aircraft in one flight condition, and its neutral point.
    ///
    /// The wheels grow with the mass that they carry, and the lift stands for the weight. So the
    /// drag of a landing gear holds in level flight only.
    pub fn forces<T: Scalar>(
        &self,
        design: &Design<T>,
        concept: Concept,
        flight: &Flight<T>,
    ) -> Result<Forces<T>, AeroError> {
        let mut lattice = Lattice::new(sheets(design, self.grid, flight.tail_angle))?;
        let flow = lattice.solve(flight.angle.re())?;

        // The wing and tail. The lattice gives the lift, induced drag, and moment, and
        // each strip takes the drag of its airfoil at the lift that the lattice gives it.
        let (strip_drag, drag_weights) = self.strip_drag(design, flight, &flow)?;
        let up = lift_direction(flight.angle);
        let along = drag_direction(flight.angle);
        let (force, moment) = flow.totals();
        let [lift_change, drag_change, moment_change, surface_change] = flow
            .changes([
                flow.force_weights(&up),
                flow.force_weights(&along),
                flow.moment_weights(),
                flow.strip_weights(&drag_weights),
            ])?
            .map(|change| change.at(flight.angle));
        let lift = up.dot(&force) + lift_change;
        let neutral_point = neutral_point(
            &mut lattice,
            &design.body,
            flight.angle,
            lift,
            moment_change + moment.y,
        )?;

        let pressure = flight.dynamic_pressure();
        let surfaces = (strip_drag + surface_change + self.fin_drag(design, flight)?)
            * pressure
            * self.factors.surface_drag;
        let along_body = pressure * self.factors.body_drag;
        let body = body::drag_area(&design.body, flight) * along_body;
        let booms = match &design.body.boom {
            Some(boom) => body::boom_drag_area(boom, flight) * along_body,
            None => T::from(0.0),
        };
        let drag = Drag {
            induced: pressure * (along.dot(&force) + drag_change),
            surfaces,
            body,
            booms,
            fittings: (surfaces + body + booms) * self.factors.fittings_share,
            flap_gaps: match concept.lift {
                Lift::Plain => T::from(0.0),
                Lift::Flapped => surfaces * self.factors.flap_gap,
            },
            pods: match concept.motors {
                Motors::One => T::from(0.0),
                Motors::Two => self.pod_drag(&design.power.motor, flight) * concept.motors.count(),
            },
            landing_gear: match &design.landing_gear {
                None => T::from(0.0),
                Some(gear) => {
                    // In level flight the lift is the weight.
                    let takeoff_mass = pressure * lift / GRAVITY;
                    let wheels = gear.wheel_area(takeoff_mass) * self.factors.wheel_drag;
                    let struts = gear.strut_area(takeoff_mass) * self.factors.strut_drag;
                    (wheels + struts) * pressure
                }
            },
        };
        let upset = body::upsetting_moment(&design.body) * flight.angle;
        Ok(Forces {
            lift: pressure * lift,
            drag,
            neutral_point,
            moment: pressure * (moment_change + upset + moment.y),
        })
    }

    /// Area of a V tail, divided by that of the level tail and the fin that it replaces.
    pub fn vee_tail_area(&self) -> f64 {
        self.factors.vee_tail_area
    }

    pub fn sections(&self) -> &Sections {
        &self.sections
    }

    /// The same model with other airfoil results.
    pub(crate) fn on_trial(&self, trial: Trial) -> Self {
        Self {
            sections: self.sections.on_trial(trial),
            ..self.clone()
        }
    }

    pub(crate) fn constants(&self) -> &Properties {
        &self.constants
    }

    /// The same model with one constant a `share` of the way to an end of its range.
    pub(crate) fn shifted(&self, name: &str, bound: Bound, share: f64) -> Result<Self, AeroError> {
        let constants = self.constants.shifted(name, bound, share)?;
        Ok(Self {
            factors: Factors::read(&constants)?,
            constants,
            ..self.clone()
        })
    }

    /// Airfoil drag of the wing and tail, divided by dynamic pressure, with each strip
    /// at the lift that `flow` gives it.
    ///
    /// The strip forces in `flow` are plain numbers, so the first value lacks how the
    /// drag varies with them. The second value is the growth of the drag with the force
    /// on each strip. [`Flow::strip_weights`] takes it to find that variation.
    fn strip_drag<T: Scalar>(
        &self,
        design: &Design<T>,
        flight: &Flight<T>,
        flow: &Flow<'_, T>,
    ) -> Result<(T, Vec<Vec3>), AeroError> {
        let up = lift_direction(flight.angle);
        let sections = [
            wing_section(&design.wing, Flap::Up),
            symmetric(&design.tail.surface),
        ];
        let mut drag = T::from(0.0);
        let mut weights = Vec::new();
        for strip in flow.strips() {
            let section = self.sections.at_lift(
                &sections[strip.sheet],
                flight.reynolds(strip.chord),
                strip.lift(&up) / strip.area,
            )?;
            // Both halves.
            drag += section.drag * strip.area * 2.0;
            weights.push(strip.across(&up) * section.drag_per_lift);
        }
        Ok((drag, weights))
    }

    /// Airfoil drag of the fin, divided by dynamic pressure. The fin makes no lift in
    /// straight flight.
    fn fin_drag<T: Scalar>(&self, design: &Design<T>, flight: &Flight<T>) -> Result<T, AeroError> {
        let Some(fin) = &design.tail.fin else {
            return Ok(T::from(0.0));
        };
        let reynolds = flight.reynolds(fin.mean_chord());
        let section = self
            .sections
            .at_angle(&symmetric(fin), reynolds, T::from(0.0))?;
        Ok(section.drag * fin.area())
    }

    /// Drag of the housing of one motor on the wing.
    fn pod_drag<T: Scalar>(&self, motor: &Motor<T>, flight: &Flight<T>) -> T {
        let diameter = motor.mass.powf(1.0 / 3.0) * self.factors.pod_diameter;
        let frontal_area = diameter * diameter * (std::f64::consts::PI / 4.0);
        flight.dynamic_pressure() * frontal_area * self.factors.pod_drag
    }
}

/// Where the moment stays the same as the angle of attack grows, as a distance behind
/// the nose. `lift` and `moment` are those of the lattice at `angle`, divided by dynamic
/// pressure. A second solution at a larger angle gives their slopes.
fn neutral_point<T: Scalar>(
    lattice: &mut Lattice<T>,
    body: &Body<T>,
    angle: T,
    lift: T,
    moment: T,
) -> Result<T, AeroError> {
    /// Change in angle of attack, in radians.
    const STEP: f64 = 0.02;
    let more = angle + STEP;
    let flow = lattice.solve(more.re())?;
    let up = lift_direction(more);
    let (force, nose_moment) = flow.totals();
    let [lift_change, moment_change] = flow
        .changes([flow.force_weights(&up), flow.moment_weights()])?
        .map(|change| change.at(more));
    let more_lift = up.dot(&force) + lift_change;
    let more_moment = moment_change + nose_moment.y;
    let upset = body::upsetting_moment(body) * STEP;
    Ok(-(more_moment - moment + upset) / (more_lift - lift))
}

fn wing_section<T: Scalar>(wing: &Wing<T>, flap: Flap) -> Section<T> {
    (wing.airfoil).section(wing.camber, wing.surface.thickness_ratio, flap)
}

fn symmetric<T: Scalar>(surface: &Surface<T>) -> Section<T> {
    Airfoil::generic().section(T::from(0.0), surface.thickness_ratio, Flap::Up)
}

/// The constants in `data/aerodynamics.toml`.
#[derive(Debug, Clone, Copy)]
struct Factors {
    fittings_share: f64,
    surface_drag: f64,
    flap_gap: f64,
    body_drag: f64,
    wing_max_lift: f64,
    flap_max_lift: f64,
    pod_drag: f64,
    pod_diameter: f64,
    wheel_drag: f64,
    strut_drag: f64,
    vee_tail_area: f64,
}

impl Factors {
    fn read(constants: &Properties) -> Result<Self, PropertyError> {
        Ok(Self {
            fittings_share: constants.get("fittings.share")?,
            surface_drag: constants.get("surface.drag")? * constants.get("surface.section_drag")?,
            flap_gap: constants.get("surface.flap_gap")?,
            body_drag: constants.get("body.drag")?,
            wing_max_lift: constants.get("max_lift.wing")? * constants.get("max_lift.section")?,
            flap_max_lift: constants.get("max_lift.flap")?,
            pod_drag: constants.get("pod.drag")?,
            pod_diameter: constants.get("pod.diameter")?,
            wheel_drag: constants.get("landing_gear.wheel_drag")?,
            strut_drag: constants.get("landing_gear.strut_drag")?,
            vee_tail_area: constants.get("vee_tail.area")?,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Error)]
pub enum AeroError {
    #[error("data/aerodynamics.toml: {0}")]
    Constants(#[from] PropertyError),
    #[error("the airfoil model failed: {0}")]
    Section(String),
    #[error("the outline of `{name}` {reason}")]
    Outline { name: String, reason: String },
    #[error("the vortex lattice failed: {0}")]
    Lattice(String),
    #[error(
        "the airfoil at {angle:.1} degrees and Reynolds number {reynolds:.0} is outside \
         the range of Bora, which reports a confidence of {confidence:.2}"
    )]
    SectionOutOfRange {
        confidence: f64,
        angle: f64,
        reynolds: f64,
    },
    #[error("the airfoil stalls before it reaches a lift coefficient of {lift:.2}")]
    LiftOutOfReach { lift: f64 },
    #[error("the airfoil has no stall below 24 degrees")]
    NoStall,
    #[error("the search for the angle at which the wing stalls did not settle")]
    NoWingStall,
}

impl AeroError {
    fn section(error: impl std::fmt::Display) -> Self {
        Self::Section(error.to_string())
    }

    fn lattice(error: impl std::fmt::Display) -> Self {
        Self::Lattice(error.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Gear D of NACA Report 518, figures 6 and 19, with the longer strut and a lift
    /// coefficient of 0.4. It has a wheel, a bare strut, and a bare fork, and a drag of
    /// 13.1 lb at 100 miles per hour. The wheel's drag comes from other tests in the report.
    #[test]
    fn landing_gear_in_a_wind_tunnel() {
        const MEASURED: f64 = 13.1 / 25.6;
        const SQUARE_INCHES: f64 = 144.0;
        let factors = Aerodynamics::new(Grid::COARSE).unwrap().factors;
        let wheel = 15.0 * 5.31 * factors.wheel_drag;
        let strut_and_fork = (1.5 * 15.75 + 0.75 * 7.5) * factors.strut_drag;
        let calculated = (wheel + strut_and_fork) / SQUARE_INCHES;
        println!("{calculated:.3} ft2, measured {MEASURED:.3}");
        assert!((calculated / MEASURED - 1.0).abs() < 0.2);
    }
}
