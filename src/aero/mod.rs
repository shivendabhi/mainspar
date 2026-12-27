//! Lift, drag, trim, stability, and stall of a [`Design`].
//!
//! Zephyr gives the lift and induced drag of the wing and tail, and Bora gives the
//! drag and greatest lift of their airfoils. The body, stall, and stability methods
//! are in this module.

mod body;
mod lattice;
mod section;
mod stall;

use thiserror::Error;
use zephyr_vlm::core::Vec3;

pub use lattice::Grid;
pub use section::{Airfoil, Flap, SectionFlow, Sections};
pub use stall::{Stall, WingStall};

use crate::Scalar;
use crate::design::{Design, Motor, Surface, Wing};
use crate::material::{Bound, Properties, PropertyError};
use lattice::{Lattice, Sheet, Strip};

#[derive(Debug, Clone, PartialEq, Error)]
pub enum AeroError {
    #[error("data/aerodynamics.toml: {0}")]
    Constants(#[from] PropertyError),
    #[error("the airfoil model failed: {0}")]
    Section(String),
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
}

impl AeroError {
    fn section(error: impl std::fmt::Display) -> Self {
        Self::Section(error.to_string())
    }

    fn lattice(error: impl std::fmt::Display) -> Self {
        Self::Lattice(error.to_string())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Air {
    pub density: f64,
    /// Dynamic viscosity.
    pub viscosity: f64,
}

/// One steady flight condition.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Flight<T> {
    pub air: Air,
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

/// Forces on the whole aircraft, in newtons.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Forces<T> {
    pub lift: T,
    pub induced_drag: T,
    /// Airfoil drag of the wing and the tail surfaces.
    pub surface_drag: T,
    /// Drag of the body and the booms.
    pub body_drag: T,
    /// Drag of joints, gaps, hatches, antennas, and other fittings.
    pub fittings_drag: T,
    /// Nose-up moment about the nose, in newton metres.
    moment: T,
}

impl<T: Scalar> Forces<T> {
    pub fn drag(&self) -> T {
        self.induced_drag + self.surface_drag + self.body_drag + self.fittings_drag
    }

    /// Nose-up moment about a point at a distance behind the nose. An aircraft is
    /// in trim when the moment about its centre of gravity is zero.
    pub fn moment_about(&self, x: T) -> T {
        self.moment + self.lift * x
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
            vee_tail_area: constants.get("vee_tail.area")?,
        })
    }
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

    /// Drag that the gaps of raised flaps add.
    pub fn flap_gap_drag<T: Scalar>(&self, forces: &Forces<T>) -> T {
        forces.surface_drag * self.factors.flap_gap
    }

    /// Drag of the housing of one motor on the wing.
    pub fn pod_drag<T: Scalar>(&self, motor: &Motor<T>, flight: &Flight<T>) -> T {
        let diameter = motor.mass.powf(1.0 / 3.0) * self.factors.pod_diameter;
        let frontal_area = diameter * diameter * (std::f64::consts::PI / 4.0);
        flight.dynamic_pressure() * frontal_area * self.factors.pod_drag
    }

    /// Area of a V tail, divided by that of the level tail and the fin that it replaces.
    pub fn vee_tail_area(&self) -> f64 {
        self.factors.vee_tail_area
    }

    pub fn sections(&self) -> &Sections {
        &self.sections
    }

    pub fn forces<T: Scalar>(
        &self,
        design: &Design<T>,
        flight: &Flight<T>,
    ) -> Result<Forces<T>, AeroError> {
        let mut lattice = Lattice::new(self.sheets(design, flight.tail_angle))?;
        let flow = lattice.solve(flight.angle.re())?;

        // The strip forces are plain numbers here. `changes` adds how they vary.
        let [up, along] = [lift_direction(flight.angle), drag_direction(flight.angle)];
        let airfoils = [wing_airfoil(&design.wing), symmetric(&design.tail.surface)];
        let mut surface_drag = T::from(0.0);
        let mut drag_weights = Vec::new();
        for strip in flow.strips() {
            let section = self.sections.at_lift(
                &airfoils[strip.sheet],
                Flap::Up,
                flight.reynolds(strip.chord),
                strip_lift(&up, &strip) / strip.area,
            )?;
            surface_drag += section.drag * strip.area * 2.0;
            let direction = strip_direction(&up, &strip).map(|x| x.re());
            drag_weights.push(Vec3::from(direction) * section.drag_per_lift);
        }
        let (force, moment) = flow.totals();
        let zero = Vec3::zeros();
        let [lift_change, drag_change, moment_change, surface_change] = flow
            .changes([
                flow.total_weights(real(&up), zero),
                flow.total_weights(real(&along), zero),
                flow.total_weights(zero, Vec3::y()),
                flow.strip_weights(&drag_weights),
            ])?
            .map(|change| change.shape + (flight.angle - flight.angle.re()) * change.per_angle);

        // The fin makes no lift in straight flight.
        let fin_drag = match &design.tail.fin {
            Some(fin) => {
                let reynolds = flight.reynolds(fin.mean_chord());
                let airfoil = symmetric(fin);
                let section = self
                    .sections
                    .at_angle(&airfoil, Flap::Up, reynolds, T::from(0.0))?;
                section.drag * fin.area()
            }
            None => T::from(0.0),
        };
        let pressure = flight.dynamic_pressure();
        let upset = body::upsetting_moment(&design.body) * flight.angle;
        let surface_drag =
            (surface_drag + surface_change + fin_drag) * pressure * self.factors.surface_drag;
        let body_drag = body::drag_area(&design.body, flight) * pressure * self.factors.body_drag;
        Ok(Forces {
            lift: pressure * (dot(&up, &force) + lift_change),
            induced_drag: pressure * (dot(&along, &force) + drag_change),
            surface_drag,
            body_drag,
            fittings_drag: (surface_drag + body_drag) * self.factors.fittings_share,
            moment: pressure * (moment_change + upset + moment.y),
        })
    }

    /// Distance of the neutral point behind the nose, with the controls held still.
    pub fn neutral_point<T: Scalar>(
        &self,
        design: &Design<T>,
        flight: &Flight<T>,
    ) -> Result<T, AeroError> {
        /// Change in angle of attack, in radians.
        const STEP: f64 = 0.02;
        let mut lattice = Lattice::new(self.sheets(design, flight.tail_angle))?;
        let mut loads_at = |angle: T| {
            let up = lift_direction(angle);
            let flow = lattice.solve(angle.re())?;
            let (force, moment) = flow.totals();
            let changes = flow.changes([
                flow.total_weights(real(&up), Vec3::zeros()),
                flow.total_weights(Vec3::zeros(), Vec3::y()),
            ])?;
            let [lift, moment_change] =
                changes.map(|change| change.shape + (angle - angle.re()) * change.per_angle);
            Ok::<_, AeroError>((dot(&up, &force) + lift, moment_change + moment.y))
        };
        let (lift, moment) = loads_at(flight.angle)?;
        let (more_lift, more_moment) = loads_at(flight.angle + STEP)?;
        let upset = body::upsetting_moment(&design.body) * STEP;
        Ok(-(more_moment - moment + upset) / (more_lift - lift))
    }

    fn sheets<T: Scalar>(&self, design: &Design<T>, tail_angle: T) -> Vec<Sheet<T>> {
        let tail = &design.tail;
        vec![
            wing_sheet(&design.wing, self.grid.wing, None),
            sheet(
                &tail.surface,
                tail.dihedral,
                self.grid.tail,
                [design.wing.x + tail.arm, tail.height],
                |_, _| -tail_angle,
            ),
        ]
    }
}

fn wing_airfoil<T: Scalar>(wing: &Wing<T>) -> Airfoil<T> {
    Airfoil {
        camber: wing.camber,
        thickness_ratio: wing.surface.thickness_ratio,
    }
}

fn symmetric<T: Scalar>(surface: &Surface<T>) -> Airfoil<T> {
    Airfoil {
        camber: T::from(0.0),
        thickness_ratio: surface.thickness_ratio,
    }
}

/// Part of the semispan that the flap covers, from the root.
const FLAP_SPAN: f64 = 0.6;

/// `flap_angle` is in radians, for a flap that is down.
fn wing_sheet<T: Scalar>(wing: &Wing<T>, grid: [usize; 2], flap_angle: Option<T>) -> Sheet<T> {
    let zero = T::from(0.0);
    sheet(&wing.surface, zero, grid, [wing.x, zero], |span, x| {
        let slope = wing.camber * section::camber_slope(x) + wing.washout * span;
        match flap_angle {
            Some(angle) if x > section::FLAP_HINGE => slope - angle * flap_share(span, grid[1]),
            _ => slope,
        }
    })
}

/// Part of the flap angle that the lattice turns through at a strip edge.
///
/// The angle varies in a straight line between edges. The edges next to the end of
/// the flap turn partly, so that the flap covers [`FLAP_SPAN`] on every grid.
fn flap_share(span: f64, strips: usize) -> f64 {
    ((FLAP_SPAN - span) * strips_per_semispan(strips) + 0.5).clamp(0.0, 1.0)
}

/// Inner edge of strip `j`, as a fraction of the semispan.
///
/// The strips are equally wide and stop a quarter of a strip before the tip. Hough
/// ("Remarks on Vortex-Lattice Methods", Journal of Aircraft, 1973) shows that a
/// lattice then gives the right lift and induced drag with few strips.
fn strip_edge(j: usize, strips: usize) -> f64 {
    j as f64 / strips_per_semispan(strips)
}

fn strips_per_semispan(strips: usize) -> f64 {
    strips as f64 + 0.25
}

/// Nodes of a surface whose quarter chord line is straight across the span.
///
/// `slope` gives how steeply the surface rises towards the rear, for fractions of the
/// semispan and the chord. Each panel takes the slope at three quarters of its chord,
/// where the lattice applies the flow condition. A few panels then give the lift and
/// moment of a cambered airfoil.
fn sheet<T: Scalar>(
    surface: &Surface<T>,
    dihedral: T,
    [chordwise, spanwise]: [usize; 2],
    [quarter_chord, height]: [T; 2],
    slope: impl Fn(f64, f64) -> T,
) -> Sheet<T> {
    let panel = 1.0 / chordwise as f64;
    let (sin, cos) = dihedral.sin_cos();
    // Nodes of one strip edge, from leading to trailing edge.
    let edge = |j: usize| {
        let span = strip_edge(j, spanwise);
        let chord = surface.chord_at(span);
        let slopes: Vec<T> = (0..chordwise)
            .map(|i| slope(span, (i as f64 + 0.75) * panel))
            .collect();
        // Height above the leading edge.
        let rise_to = |x: f64| -> T {
            slopes
                .iter()
                .enumerate()
                .map(|(i, slope)| *slope * (x - i as f64 * panel).clamp(0.0, panel))
                .sum()
        };
        let quarter = rise_to(0.25);
        let out = surface.span * (0.5 * span);
        (0..=chordwise)
            .map(|i| {
                let x = i as f64 * panel;
                [
                    quarter_chord + chord * (x - 0.25),
                    out * cos,
                    height + out * sin + chord * (rise_to(x) - quarter),
                ]
            })
            .collect::<Vec<_>>()
    };
    let edges: Vec<_> = (0..=spanwise).map(edge).collect();
    Sheet {
        rows: (0..=chordwise)
            .map(|i| edges.iter().map(|edge| edge[i]).collect())
            .collect(),
        dihedral: [cos, sin],
    }
}

/// Directions in the plane of symmetry, as x and z.
fn lift_direction<T: Scalar>(angle: T) -> [T; 2] {
    [-angle.sin(), angle.cos()]
}

fn drag_direction<T: Scalar>(angle: T) -> [T; 2] {
    [angle.cos(), angle.sin()]
}

fn dot<T: Scalar>(direction: &[T; 2], force: &Vec3) -> T {
    direction[0] * force.x + direction[1] * force.z
}

/// Across the air and the span of a strip on the right half. `up` is the lift direction of
/// the whole aircraft.
fn strip_direction<T: Scalar>(up: &[T; 2], strip: &Strip<T>) -> [T; 3] {
    let [cos, sin] = strip.dihedral;
    [up[0] * cos, -up[1] * sin, up[1] * cos]
}

/// Lift of a strip, divided by dynamic pressure.
fn strip_lift<T: Scalar>(up: &[T; 2], strip: &Strip<T>) -> T {
    let [x, y, z] = strip_direction(up, strip);
    x * strip.force.x + y * strip.force.y + z * strip.force.z
}

fn real<T: Scalar>(direction: &[T; 2]) -> Vec3 {
    Vec3::new(direction[0].re(), 0.0, direction[1].re())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_flap_covers_the_same_span_on_every_grid() {
        for strips in [5, 8, 12, 30] {
            let covered: f64 = (0..strips)
                .map(|j| {
                    let [a, b] = [j, j + 1].map(|j| strip_edge(j, strips));
                    0.5 * (flap_share(a, strips) + flap_share(b, strips)) * (b - a)
                })
                .sum();
            assert!((covered - FLAP_SPAN).abs() < 1e-12, "{covered}");
        }
    }
}
