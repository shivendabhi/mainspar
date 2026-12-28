//! From a set of unknowns to an aircraft and what it can do.

use nalgebra::{Const, SVector, U1};
use num_dual::{Derivative, Dual64, DualSVec64};

use crate::Scalar;
use crate::aero::Flight;
use crate::corrections::{Correction, CorrectionError, Quantity, ratio};
use crate::design::Concept;
use crate::goal::Flown;
use crate::loads::{LoadRequirements, WingStiffness};
use crate::optimize::Values;
use crate::sizing::geometry::CLEARANCE;
use crate::sizing::unknowns::{COUNT, NAMES, Unknowns, Variable};
use crate::sizing::{Aircraft, Brief, Models, Performance, SizingError};
use crate::structure::{Construction, WingFlex};

/// One concept to size for a brief, with everything that stays the same while the unknowns
/// change.
pub(crate) struct Problem<'a> {
    pub(super) brief: &'a Brief,
    pub(super) concept: Concept,
    pub(super) models: &'a Models,
    pub(super) construction: Construction,
    /// Mass of the housings divided by the mass of motors on the wing.
    pub(super) pod_share: f64,
    /// Mass of the flap servos once built in, divided by their mass before.
    pub(super) flap_hardware: f64,
    /// Width and height of the body, around the payload.
    pub(super) section: [f64; 2],
    pub(super) corrections: Vec<Correction>,
    pub(super) variables: [Variable; COUNT],
    /// The unknowns that the brief gives.
    given: [Option<f64>; COUNT],
    /// Places of the other unknowns. The optimizer sees only these, scaled, and calls them
    /// `x`.
    pub(super) free: Vec<usize>,
    /// Of `x`.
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
        let variables = Unknowns::of(brief, concept.lift).into_array();
        for (index, value) in brief.fixed.into_array().into_iter().enumerate() {
            let (low, high) = variables[index].range;
            if let Some(value) = value
                && !(low..=high).contains(&value)
            {
                return Err(SizingError::FixedOutOfRange {
                    name: NAMES[index],
                    value,
                    low,
                    high,
                });
            }
        }
        let (payload_mass, distance) = brief.open();
        let given = Unknowns {
            payload_mass: payload_mass.is_none().then_some(brief.mission.payload.mass),
            distance: distance.is_none().then_some(brief.mission.distance),
            ..brief.fixed
        }
        .into_array();
        let free: Vec<usize> = (0..COUNT).filter(|&index| given[index].is_none()).collect();
        Ok(Self {
            brief,
            concept,
            models,
            corrections: brief.corrections.fit(properties, models)?,
            pod_share: properties.get("allowance.motor_pods")?,
            flap_hardware: properties.get("allowance.flap_hardware")?,
            section: construction.body.cross_section.around(width, height),
            construction,
            bounds: free
                .iter()
                .map(|&index| variables[index].bounds())
                .collect(),
            variables,
            given,
            free,
        })
    }

    /// Whether an aircraft can have these unknowns at all. They may lie outside the ranges
    /// that sizing keeps to.
    pub(crate) fn check(&self, unknowns: &Unknowns<f64>) -> Result<(), SizingError> {
        for (index, value) in unknowns.into_array().into_iter().enumerate() {
            let low = self.variables[index].range.0;
            if !(value.is_finite() && (low < 0.0 || value > 0.0 || value == low)) {
                return Err(SizingError::NotADesign {
                    name: NAMES[index],
                    value,
                });
            }
        }
        Ok(())
    }

    /// The shaft speed in cruise at which the thrust of a design is `drag`.
    pub(crate) fn level_shaft_speed(
        &self,
        design: &Unknowns<f64>,
        drag: f64,
    ) -> Result<f64, SizingError> {
        const ROUNDS: usize = 20;
        let power = self.design(&design.map(Dual64::from)).power;
        let mut shaft_speed = design.cruise_shaft_speed;
        for _ in 0..ROUNDS {
            let point = self.models.power.operate(
                &power,
                self.concept.motors,
                self.brief.mission.air(),
                design.airspeed.into(),
                Dual64::from(shaft_speed).derivative(),
            )?;
            let step = (drag - point.thrust.re) / point.thrust.eps;
            shaft_speed += step;
            if step.abs() < 1e-9 * shaft_speed {
                return Ok(shaft_speed);
            }
        }
        Err(CorrectionError::TooMuchDrag(drag).into())
    }

    /// Flies one aircraft through the mission.
    ///
    /// Nothing iterates here. The unknowns include the angles and the shaft speeds, and the
    /// requirements say by how much they do not fit together yet. The optimizer closes that
    /// gap while it improves the design.
    pub(crate) fn evaluate<T: Scalar>(
        &self,
        unknowns: &Unknowns<T>,
    ) -> Result<Aircraft<T>, SizingError> {
        let mission = &self.brief.mission;
        let aerodynamics = &self.models.aerodynamics;
        let airspeed = unknowns.airspeed;
        let design = self.design(unknowns);
        let x = self.scaled(unknowns);
        let correction = |quantity| ratio(&self.corrections, quantity, &x);

        // Lift and trim. In level flight the lift is the weight, and in trim the centre of
        // gravity is where the lift acts.
        let cruise = Flight {
            air: mission.air(),
            airspeed,
            angle: unknowns.angle,
            tail_angle: unknowns.tail_angle,
        };
        let forces = aerodynamics.forces(&design, self.concept, &cruise)?;
        if forces.lift.re() <= 0.0 {
            return Err(SizingError::NoLift);
        }
        let centre = -forces.moment_about(T::from(0.0)) / forces.lift;
        let stall = aerodynamics.stall(
            &design,
            self.concept.lift,
            &mission.air(),
            mission.stall_speed,
            centre,
        )?;
        let stall = stall.scaled(correction(&Quantity::StallLift));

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

        let flight_time = mission.flight_time(unknowns.distance, airspeed);
        let performance = Performance {
            lift: forces.lift,
            drag: forces.drag.scaled(correction(&Quantity::Drag)),
            static_margin: (forces.neutral_point - centre) / design.wing.surface.mean_chord(),
            stall,
            cruise_shaft_speed: unknowns.cruise_shaft_speed,
            cruise_power,
            climb_shaft_speed: unknowns.climb_shaft_speed,
            climb_power,
            flight_time,
            energy_used: mission.energy_used(
                flight_time,
                cruise_power.chemical_power,
                climb_power.chemical_power,
                self.brief.avionics.power,
            ) * correction(&Quantity::Energy),
            stored_energy: self.models.power.stored_energy(&design.power.battery),
        };

        // Mass. The loads follow from the takeoff mass, and the parts must add up to it.
        let loads = LoadRequirements {
            wing_stiffness: WingStiffness {
                bending: correction(&Quantity::WingBending),
                twist: correction(&Quantity::WingTwist),
            },
            ..self.brief.rules.loads(mission, airspeed)
        };
        let (masses, battery_x) = self.weigh(
            &design,
            unknowns.payload_mass,
            &loads,
            performance.takeoff_mass(),
            centre,
            &x,
        );

        let wing_flex = WingFlex::new(
            &design.wing,
            &self.construction.wing,
            &loads,
            performance.takeoff_mass(),
            airspeed,
        )
        .expect("every wing style has a spar and a sized skin");

        let mut requirements = self.requirements(
            &design,
            &performance,
            &loads,
            unknowns,
            masses.total(),
            battery_x,
        );
        requirements.extend(self.twist_limits(&wing_flex, loads.airspeed));
        let flown = Flown {
            takeoff_mass: performance.takeoff_mass(),
            payload_mass: unknowns.payload_mass,
            distance: unknowns.distance,
            flight_time,
            airspeed,
            energy_used: performance.energy_used,
            stored_energy: performance.stored_energy,
            wing_span: design.wing.surface.span,
            wing_area: design.wing.surface.area(),
        };
        let log_burden = self.brief.goal.log_burden(&flown);
        if !log_burden.re().is_finite() {
            return Err(SizingError::Score);
        }
        Ok(Aircraft {
            log_burden,
            flown,
            unknowns: *unknowns,
            design,
            masses,
            cruise,
            wing_flex,
            performance,
            requirements,
            at_model_limit: self.at_model_limit(unknowns),
        })
    }

    /// The unknowns that touch an end of their range. The ones that the mission gives have no
    /// range.
    fn at_model_limit<T: Scalar>(&self, unknowns: &Unknowns<T>) -> Vec<&'static str> {
        const TOUCHING: f64 = 1e-6;
        let unknowns = unknowns.into_array();
        (0..COUNT)
            .filter(|&index| {
                let variable = &self.variables[index];
                let (low, high) = variable.bounds();
                let x = variable.scaled(unknowns[index].re());
                low < high && (x - low < TOUCHING || high - x < TOUCHING)
            })
            .map(|index| NAMES[index])
            .collect()
    }

    /// The aircraft that `x` stands for.
    pub(crate) fn aircraft(&self, x: &[f64]) -> Result<Aircraft, SizingError> {
        self.evaluate(&self.unknowns(x))
    }

    /// The logarithm of the burden and every requirement, with gradients with respect to
    /// `x`. `None` where the models have no value.
    pub(crate) fn values(&self, x: &[f64]) -> Option<Values> {
        type Dual = DualSVec64<COUNT>;
        let slopes = |value: &Dual| {
            let slopes = value.eps.unwrap_generic(Const::<COUNT>, U1);
            let slopes = &slopes.as_slice()[..self.free.len()];
            slopes
                .iter()
                .all(|slope| slope.is_finite())
                .then(|| slopes.to_vec())
        };
        let x: Vec<Dual> = (x.iter().enumerate())
            .map(|(place, x)| {
                let mut slope = SVector::zeros();
                slope[place] = 1.0;
                Dual::new(*x, Derivative::some(slope))
            })
            .collect();
        let unknowns = self.unknowns(&x);
        let aircraft = self.evaluate(&unknowns).ok()?;
        let objective = &aircraft.log_burden;
        let excesses = || aircraft.requirements.iter().map(|r| &r.excess);
        Some(Values {
            objective: objective.re,
            objective_gradient: slopes(objective)?,
            constraints: excesses().map(|excess| excess.re).collect(),
            constraint_gradients: excesses().map(slopes).collect::<Option<_>>()?,
        })
    }

    pub(super) fn unknowns<T: Scalar>(&self, x: &[T]) -> Unknowns<T> {
        let mut x = x.iter();
        Unknowns::from_array(std::array::from_fn(|index| match self.given[index] {
            Some(value) => T::from(value),
            None => self.variables[index].unscaled(*x.next().expect("a value for each unknown")),
        }))
    }

    /// Every unknown as the optimizer sees it, the ones that the brief gives included.
    pub(crate) fn scaled<T: Scalar>(&self, unknowns: &Unknowns<T>) -> Vec<T> {
        let unknowns = unknowns.into_array();
        let pairs = self.variables.iter().zip(unknowns);
        pairs
            .map(|(variable, value)| variable.scaled(value))
            .collect()
    }

    /// The `x` nearest to an aircraft of another brief.
    pub(crate) fn nearest(&self, unknowns: &Unknowns<f64>) -> Vec<f64> {
        let unknowns = unknowns.into_array();
        self.free
            .iter()
            .zip(&self.bounds)
            .map(|(&index, &(low, high))| {
                let x = self.variables[index].scaled(unknowns[index]);
                x.clamp(low, high)
            })
            .collect()
    }

    pub(crate) fn bounds(&self) -> &[(f64, f64)] {
        &self.bounds
    }
}
