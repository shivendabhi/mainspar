//! From a set of unknowns to an aircraft and what it can do.

use nalgebra::{Const, SVector, U1};
use num_dual::{Derivative, DualSVec64};

use crate::Scalar;
use crate::aero::{Flight, Forces};
use crate::design::{Aircraft, Concept, Design, Drag, Lift, Motors, Performance};
use crate::material::Estimate;
use crate::optimize::Values;
use crate::sizing::geometry::CLEARANCE;
use crate::sizing::unknowns::{COUNT, Unknowns, Variable};
use crate::sizing::weighing::Weighed;
use crate::sizing::{Brief, Models, SizingError};
use crate::structure::Construction;

/// One concept to size for a brief, with everything that stays the same while the unknowns
/// change.
pub(crate) struct Problem<'a> {
    pub(super) brief: &'a Brief,
    pub(super) concept: Concept,
    pub(super) models: &'a Models,
    pub(super) construction: Construction,
    /// Mass of the housings divided by the mass of motors on the wing.
    pub(super) pod_share: Estimate,
    /// Mass of the flap servos once built in, divided by their mass before.
    pub(super) flap_hardware: Estimate,
    /// Width and height of the body, around the payload.
    pub(super) section: [f64; 2],
    pub(super) variables: [Variable; COUNT],
    /// Of the scaled unknowns.
    pub(super) bounds: Vec<(f64, f64)>,
}

impl<'a> Problem<'a> {
    pub(crate) fn new(
        brief: &'a Brief,
        concept: Concept,
        models: &'a Models,
    ) -> Result<Self, SizingError> {
        brief.check(concept)?;
        let properties = &brief.properties;
        let construction = brief.style.construction(properties)?;
        let [_, width, height] = brief
            .mission
            .payload
            .size
            .map(|size| size + 2.0 * CLEARANCE);
        let variables = Unknowns::of(concept.lift).into_array();
        Ok(Self {
            brief,
            concept,
            models,
            pod_share: properties.estimate("allowance.motor_pods")?,
            flap_hardware: properties.estimate("allowance.flap_hardware")?,
            section: construction.body.cross_section.around(width, height),
            construction,
            bounds: variables.iter().map(Variable::bounds).collect(),
            variables,
        })
    }

    /// Flies one aircraft through the mission.
    ///
    /// Nothing iterates here. The unknowns include the angles and the shaft speeds, and the
    /// requirements say by how much they do not fit together yet. The optimizer closes that
    /// gap while it improves the design.
    pub(super) fn evaluate<T: Scalar>(
        &self,
        unknowns: &Unknowns<T>,
    ) -> Result<Aircraft<T>, SizingError> {
        let mission = &self.brief.mission;
        let aerodynamics = &self.models.aerodynamics;
        let airspeed = unknowns.airspeed;
        let design = self.design(unknowns);

        // Lift and trim. In level flight the lift is the weight, and in trim the centre of
        // gravity is where the lift acts.
        let cruise = Flight {
            air: mission.air(),
            airspeed,
            angle: unknowns.angle,
            tail_angle: unknowns.tail_angle,
        };
        let forces = aerodynamics.forces(&design, &cruise)?;
        if forces.lift.re() <= 0.0 {
            return Err(SizingError::NoLift);
        }
        let centre = -forces.moment_about(T::from(0.0)) / forces.lift;
        let neutral_point = aerodynamics.neutral_point(&design, &cruise)?;
        let stall = aerodynamics.stall(
            &design,
            self.concept.lift,
            &mission.air(),
            mission.stall_speed,
            centre,
        )?;

        // Power, at one shaft speed in cruise and another in the climb.
        let run = |shaft_speed: T| {
            self.models.power.operate(
                &design.power,
                self.concept.motors,
                mission.air(),
                airspeed,
                shaft_speed,
            )
        };
        let cruise_power = run(unknowns.cruise_shaft_speed)?;
        let climb_power = run(unknowns.climb_shaft_speed)?;

        let performance = Performance {
            lift: forces.lift,
            drag: self.drag(&design, &cruise, &forces),
            static_margin: (neutral_point - centre) / design.wing.surface.mean_chord(),
            stall,
            cruise_shaft_speed: unknowns.cruise_shaft_speed,
            cruise_power,
            climb_shaft_speed: unknowns.climb_shaft_speed,
            climb_power,
            energy_used: mission.energy_used(
                airspeed,
                cruise_power.chemical_power,
                climb_power.chemical_power,
                self.brief.avionics.power,
            ),
            stored_energy: self.models.power.stored_energy(&design.power.battery),
        };

        // Mass. The loads follow from the takeoff mass, and the parts must add up to it.
        let loads = self.brief.rules.loads(mission, airspeed);
        let Weighed {
            masses,
            calculated,
            battery_x,
        } = self.weigh(&design, &loads, performance.takeoff_mass(), centre);

        let requirements = self.requirements(
            &design,
            &performance,
            &loads,
            airspeed,
            masses.total(),
            battery_x,
        );
        Ok(Aircraft {
            design,
            masses,
            calculated,
            cruise,
            performance,
            requirements,
            at_model_limit: self.at_model_limit(unknowns),
        })
    }

    fn drag<T: Scalar>(
        &self,
        design: &Design<T>,
        cruise: &Flight<T>,
        forces: &Forces<T>,
    ) -> Drag<T> {
        let aerodynamics = &self.models.aerodynamics;
        Drag {
            induced: forces.induced_drag,
            surfaces: forces.surface_drag,
            body: forces.body_drag,
            fittings: forces.fittings_drag,
            flap_gaps: match self.concept.lift {
                Lift::Plain => T::from(0.0),
                Lift::Flapped => aerodynamics.flap_gap_drag(forces),
            },
            pods: match self.concept.motors {
                Motors::One => T::from(0.0),
                Motors::Two => aerodynamics.pod_drag(&design.power.motor, cruise) * 2.0,
            },
        }
    }

    fn at_model_limit<T: Scalar>(&self, unknowns: &Unknowns<T>) -> Vec<&'static str> {
        const TOUCHING: f64 = 1e-6;
        let limits = self.variables.iter().zip(&self.bounds);
        unknowns
            .into_array()
            .iter()
            .zip(limits)
            .filter(|(value, (variable, (low, high)))| {
                let x = variable.scaled(value.re());
                x - low < TOUCHING || high - x < TOUCHING
            })
            .map(|(_, (variable, _))| variable.name)
            .collect()
    }

    /// The aircraft that the scaled unknowns `x` stand for.
    pub(crate) fn aircraft(&self, x: &[f64]) -> Result<Aircraft, SizingError> {
        self.evaluate(&self.unscaled(|i| x[i]))
    }

    /// The logarithm of takeoff mass and every requirement, with gradients with respect to
    /// the scaled unknowns `x`. `None` where the models have no value.
    pub(crate) fn values(&self, x: &[f64]) -> Option<Values> {
        type Dual = DualSVec64<COUNT>;
        let slopes = |value: &Dual| {
            let slopes = value.eps.unwrap_generic(Const::<COUNT>, U1);
            let slopes = slopes.as_slice();
            slopes
                .iter()
                .all(|slope| slope.is_finite())
                .then(|| slopes.to_vec())
        };
        let unknowns = self.unscaled(|i| {
            let mut slope = SVector::zeros();
            slope[i] = 1.0;
            Dual::new(x[i], Derivative::some(slope))
        });
        let aircraft = self.evaluate(&unknowns).ok()?;
        let objective = num_dual::DualNum::ln(&aircraft.performance.takeoff_mass());
        let excesses = || aircraft.requirements.iter().map(|r| &r.excess);
        Some(Values {
            objective: objective.re,
            objective_gradient: slopes(&objective)?,
            constraints: excesses().map(|excess| excess.re).collect(),
            constraint_gradients: excesses().map(slopes).collect::<Option<_>>()?,
        })
    }

    pub(super) fn unscaled<T: Scalar>(&self, x: impl Fn(usize) -> T) -> Unknowns<T> {
        Unknowns::from_array(std::array::from_fn(|i| self.variables[i].unscaled(x(i))))
    }

    pub(crate) fn bounds(&self) -> &[(f64, f64)] {
        &self.bounds
    }
}
