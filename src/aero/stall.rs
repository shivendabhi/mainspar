//! Greatest lift of the wing, by the critical section method.
//!
//! The wing stalls at the angle of attack where the first strip reaches the
//! greatest lift of its airfoil. The lift that the other strips still have to give
//! is not counted.

use serde::Serialize;
use std::f64::consts::PI;

use zephyr_vlm::core::Vec3;

use crate::Scalar;
use crate::aero::airfoil::{FLAP_HINGE, Flap};
use crate::aero::geometry::{flap_share, strip_edge, wing_sheet};
use crate::aero::lattice::{Direction, Flow, Lattice, lift_direction};
use crate::aero::{AeroError, Aerodynamics, Air, Airfoil, body, wing_section};
use crate::design::{Design, Lift, Wing};
use crate::loads::smaller;

/// The wing alone at its stall.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct WingStall<T> {
    /// Angle of attack of the root, in radians.
    pub angle: T,
    /// In newtons.
    pub lift: T,
    /// Nose-up moment about the nose, in newton metres.
    moment: T,
}

/// The aircraft at its stall, with the tail holding it in trim.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Stall<T> {
    pub wing: WingStall<T>,
    /// Lift of the tail, which is negative when the tail pushes down.
    pub tail_lift: T,
}

impl<T: Scalar> Stall<T> {
    pub fn lift(&self) -> T {
        self.wing.lift + self.tail_lift
    }

    /// More lift at the same angle. The aircraft stays in trim.
    pub(crate) fn scaled(self, factor: T) -> Self {
        Self {
            wing: WingStall {
                angle: self.wing.angle,
                lift: self.wing.lift * factor,
                moment: self.wing.moment * factor,
            },
            tail_lift: self.tail_lift * factor,
        }
    }
}

/// How much lift every strip has left, and what the gradients of that need.
struct Margin<T> {
    /// A smooth minimum over the strips, for the forces as they are.
    value: T,
    /// Change of `value` with the force on each strip.
    weights: Vec<Vec3>,
}

impl Aerodynamics {
    /// The greatest lift that the aircraft can hold at an airspeed, for a distance
    /// `balance` of the centre of gravity behind the nose.
    pub fn stall<T: Scalar>(
        &self,
        design: &Design<T>,
        lift: Lift,
        air: &Air,
        airspeed: f64,
        balance: T,
    ) -> Result<Stall<T>, AeroError> {
        let wing = self.wing_stall(
            &design.wing,
            design.wing.surface.thickness_ratio,
            lift,
            air,
            airspeed,
        )?;
        let pressure = 0.5 * air.density * airspeed * airspeed;
        let upset = body::upsetting_moment(&design.body) * wing.angle * pressure;
        let moment = wing.moment + wing.lift * balance + upset;
        let tail = design.wing.x + design.tail.arm;
        Ok(Stall {
            wing,
            tail_lift: moment / (tail - balance),
        })
    }

    /// The wing alone. Its airfoil gets thinner, or thicker, along straight lines
    /// from the root to `tip_thickness_ratio`.
    pub fn wing_stall<T: Scalar>(
        &self,
        wing: &Wing<T>,
        tip_thickness_ratio: T,
        lift: Lift,
        air: &Air,
        airspeed: f64,
    ) -> Result<WingStall<T>, AeroError> {
        const STEPS: usize = 20;
        let limits = self.section_limits(wing, tip_thickness_ratio, lift, air, airspeed)?;
        let flap = match lift {
            Lift::Plain => None,
            Lift::Flapped => Some(self.lattice_flap(wing, air, airspeed)?),
        };
        let mut lattice = Lattice::new(vec![wing_sheet(wing, self.grid.wing, flap)])?;

        let mut angle = 0.1;
        let mut flow = lattice.solve(angle)?;
        for _ in 0..STEPS {
            let direction = lift_direction(T::from(angle));
            let margin = margin(&flow, &direction, &limits);
            let [margin_change, lift_change, moment_change] = flow.changes([
                flow.strip_weights(&margin.weights),
                flow.force_weights(&direction),
                flow.moment_weights(),
            ])?;
            // The lift direction turns with the angle of attack.
            let turning: f64 = flow
                .strips()
                .iter()
                .zip(&margin.weights)
                .map(|(strip, weight)| 2.0 * (weight.x * strip.force.z - weight.z * strip.force.x))
                .sum();
            let slope = margin_change.per_angle + turning;
            if margin.value.re().abs() > 1e-9 {
                angle -= margin.value.re() / slope;
                flow = lattice.solve(angle)?;
                continue;
            }
            // At the stall the margin stays zero, which gives the angle its gradient.
            let shift = -(margin.value - margin.value.re() + margin_change.shape) / slope;
            let direction = lift_direction(shift + angle);
            let (force, moment) = flow.totals();
            let pressure = 0.5 * air.density * airspeed * airspeed;
            let lift = direction.dot(&force) + lift_change.shape + shift * lift_change.per_angle;
            let moment = moment_change.shape + shift * moment_change.per_angle + moment.y;
            return Ok(WingStall {
                angle: shift + angle,
                lift: lift * pressure,
                moment: moment * pressure,
            });
        }
        Err(AeroError::NoWingStall)
    }

    /// Greatest lift coefficient of the airfoil at each strip, from root to tip.
    fn section_limits<T: Scalar>(
        &self,
        wing: &Wing<T>,
        tip_thickness_ratio: T,
        lift: Lift,
        air: &Air,
        airspeed: f64,
    ) -> Result<Vec<T>, AeroError> {
        let strips = self.grid.wing[1];
        let max_lift = |airfoil: &Airfoil, camber: T, thinner: f64, span: f64, flap: Flap| {
            let chord = wing.surface.chord_at(span);
            let root = wing.surface.root_chord * wing.surface.thickness_ratio;
            let tip = wing.surface.tip_chord * tip_thickness_ratio;
            let thickness_ratio = (root + (tip - root) * span) / chord * thinner;
            let reynolds = chord * (airspeed * air.density / air.viscosity);
            let section = airfoil.section(camber, thickness_ratio, flap);
            self.sections.max_lift(&section, reynolds)
        };
        // The limit varies slowly along the span, so three stations describe it.
        let factors = &self.factors;
        let limits_with = |flap: Flap| {
            let factor = match flap {
                Flap::Up => factors.wing_max_lift,
                Flap::Down => factors.wing_max_lift * factors.flap_max_lift,
            };
            let mut limits = [T::from(0.0); 3];
            for (limit, span) in limits.iter_mut().zip([0.0, 0.5, 1.0]) {
                let mut own = max_lift(&wing.airfoil, wing.camber, 1.0, span, flap)?;
                if let Some(tested) = &wing.airfoil.lift_limit
                    && let (Some([_, own_thickness]), Some([camber, thickness])) =
                        (wing.airfoil.proportions(), tested.proportions())
                {
                    let thinner = thickness / own_thickness;
                    own = smaller(own, max_lift(tested, T::from(camber), thinner, span, flap)?);
                }
                *limit = own * factor;
            }
            Ok::<_, AeroError>(limits)
        };
        let along = |[root, middle, tip]: [T; 3], span: f64| {
            root * ((1.0 - span) * (1.0 - 2.0 * span))
                + middle * (4.0 * span * (1.0 - span))
                + tip * (span * (2.0 * span - 1.0))
        };
        let clean = limits_with(Flap::Up)?;
        let flapped = match lift {
            Lift::Plain => clean,
            Lift::Flapped => limits_with(Flap::Down)?,
        };
        Ok((0..strips)
            .map(|j| {
                let edges = [strip_edge(j, strips), strip_edge(j + 1, strips)];
                let middle = 0.5 * (edges[0] + edges[1]);
                let flap = 0.5
                    * edges
                        .map(|edge| flap_share(edge, strips))
                        .iter()
                        .sum::<f64>();
                along(clean, middle) * (1.0 - flap) + along(flapped, middle) * flap
            })
            .collect())
    }

    /// Flap angle in the lattice that adds as much lift as Bora says the real flap
    /// does. The lattice has no viscosity, so its flap turns less.
    fn lattice_flap<T: Scalar>(
        &self,
        wing: &Wing<T>,
        air: &Air,
        airspeed: f64,
    ) -> Result<T, AeroError> {
        /// Angle of attack in degrees, inside Bora's range with the flap up or down.
        const ANGLE: f64 = 5.0;
        let reynolds = wing.surface.mean_chord() * (airspeed * air.density / air.viscosity);
        let lift_with = |flap| {
            let section = wing_section(wing, flap);
            let flow = self.sections.at_angle(&section, reynolds, T::from(ANGLE))?;
            Ok::<_, AeroError>(flow.lift)
        };
        let added = lift_with(Flap::Down)? - lift_with(Flap::Up)?;
        // Thin airfoil theory for the lift of a flap.
        let hinge = (1.0 - 2.0 * FLAP_HINGE).acos();
        Ok(added / (2.0 * (PI - hinge + hinge.sin())))
    }
}

fn margin<T: Scalar>(flow: &Flow<'_, T>, direction: &Direction<T>, limits: &[T]) -> Margin<T> {
    /// Larger values bring the smooth minimum closer to the true one.
    const SHARPNESS: f64 = 60.0;
    let strips = flow.strips();
    let left: Vec<T> = strips
        .iter()
        .zip(limits)
        .map(|(strip, limit)| *limit - direction.dot(&strip.force) / strip.area)
        .collect();
    let least = left.iter().map(|x| x.re()).fold(f64::INFINITY, f64::min);
    let shares: Vec<T> = left
        .iter()
        .map(|x| (-(*x - least) * SHARPNESS).exp())
        .collect();
    let total: T = shares.iter().copied().sum();
    let value = left
        .iter()
        .zip(&shares)
        .map(|(x, share)| *x * *share)
        .sum::<T>()
        / total;
    let weights = left
        .iter()
        .zip(&shares)
        .zip(&strips)
        .map(|((x, share), strip)| {
            let share = share.re() / total.re();
            let by_margin = share * (1.0 - SHARPNESS * (x.re() - value.re()));
            // `strip_weights` counts each strip twice, for its mirror image.
            direction.plain() * (-0.5 * by_margin / strip.area.re())
        })
        .collect();
    Margin { value, weights }
}
