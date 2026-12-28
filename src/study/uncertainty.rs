//! The uncertain inputs of the models, and which concepts each of them moves in.

use std::collections::BTreeSet;

use crate::design::{Concept, Lift, Motors, TailShape};
use crate::material::{Bound, Properties, Property};
use crate::sizing::{Brief, Models, Problem, SizingError};

/// Inputs whose error is that of one airfoil. Concepts with the same kind of wing have
/// nearly the same airfoil.
const OF_AIRFOIL: [&str; 2] = ["surface.section_drag", "max_lift.section"];
/// Inputs whose error is that of one motor, controller, or propeller. Concepts with the
/// same number of motors have nearly the same parts.
const OF_DRIVE: [&str; 6] = [
    "motor_constant.coefficient",
    "no_load_torque.coefficient",
    "greatest_torque.coefficient",
    "propeller.torque",
    "propeller_mass.coefficient",
    "controller_mass.coefficient",
];
/// Inputs whose error is that of the rule for the area of a V tail.
const OF_VEE_TAIL: [&str; 1] = ["vee_tail.area"];

/// One uncertain constant, in the concepts that share its error.
pub(super) struct Input {
    /// Of the constant, such as `propeller.torque`.
    pub name: String,
    model: Model,
    affects: Affects,
}

/// The model that a constant belongs to.
#[derive(Clone, Copy)]
enum Model {
    Structure,
    Aerodynamics,
    Power,
}

/// The concepts that an error is common to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Affects {
    All,
    Wings(Lift),
    Drives(Motors),
    Tails(TailShape),
}

impl Input {
    /// Every uncertain input of the concepts that are compared.
    pub fn all(brief: &Brief, models: &Models, concepts: &[Concept]) -> Vec<Self> {
        let constants = [
            (Model::Structure, &brief.properties),
            (Model::Aerodynamics, models.aerodynamics.constants()),
            (Model::Power, models.power.constants()),
        ];
        let mut inputs = Vec::new();
        for (model, constants) in constants {
            for name in constants.uncertain() {
                inputs.extend(Affects::of(name, concepts).map(|affects| Self {
                    name: name.to_owned(),
                    model,
                    affects,
                }));
            }
        }
        inputs
    }

    /// The name of the constant, and the concepts that it moves in if not in all.
    pub fn label(&self) -> String {
        let owner = match self.affects {
            // The name of the constant says which tail it is.
            Affects::All | Affects::Tails(_) => return self.name.clone(),
            Affects::Wings(Lift::Plain) => "plain wings",
            Affects::Wings(Lift::Flapped) => "wings with flaps",
            Affects::Drives(Motors::One) => "one motor",
            Affects::Drives(Motors::Two) => "two motors",
        };
        format!("{} of {owner}", self.name)
    }

    pub fn label_at(&self, bound: Bound) -> String {
        let end = match bound {
            Bound::Low => "low",
            Bound::High => "high",
        };
        format!("{} at its {end} end", self.name)
    }

    /// The constant itself.
    pub fn property<'a>(&self, brief: &'a Brief, models: &'a Models) -> &'a Property {
        let constants = match self.model {
            Model::Structure => &brief.properties,
            Model::Aerodynamics => models.aerodynamics.constants(),
            Model::Power => models.power.constants(),
        };
        constants
            .property(&self.name)
            .expect("the input came from these constants")
    }

    /// Moves the input by a `share` of the way to an end of its range, in the concepts that
    /// it affects.
    pub fn shift(
        &self,
        bound: Bound,
        share: f64,
        brief: &mut Brief,
        models: &mut Models,
    ) -> Result<(), SizingError> {
        let name = &self.name;
        let shift = |properties: &mut Properties, models: &mut Models| -> Result<(), SizingError> {
            match self.model {
                Model::Structure => *properties = properties.shifted(name, bound, share)?,
                Model::Aerodynamics => {
                    models.aerodynamics = models.aerodynamics.shifted(name, bound, share)?;
                }
                Model::Power => models.power = models.power.shifted(name, bound, share)?,
            }
            Ok(())
        };
        let affects = |concept| self.affects.includes(concept);
        (brief.corrections).shift(&brief.properties, models, affects, shift)?;
        shift(&mut brief.properties, models)
    }

    /// The brief and the models with the input at one end of its range, or `None` when that
    /// changes nothing for the aircraft `x`. Most inputs belong to materials that the
    /// aircraft does not have.
    pub fn at(
        &self,
        bound: Bound,
        concept: Concept,
        x: &[f64],
        brief: &Brief,
        models: &Models,
    ) -> Result<Option<(Brief, Models)>, SizingError> {
        if !self.affects.includes(concept) {
            return Ok(None);
        }
        let nominal = Problem::new(brief, concept, models)?.aircraft(x)?;
        let (mut brief, mut models) = (brief.clone(), models.clone());
        self.shift(bound, 1.0, &mut brief, &mut models)?;
        let same = Problem::new(&brief, concept, &models)?
            .aircraft(x)
            .is_ok_and(|moved| moved.requirements == nominal.requirements);
        Ok((!same).then_some((brief, models)))
    }
}

impl Affects {
    /// The separate errors of one constant, for the concepts that are compared.
    fn of(name: &str, concepts: &[Concept]) -> impl Iterator<Item = Self> {
        let affects = |concept: &Concept| {
            if OF_AIRFOIL.contains(&name) {
                Some(Self::Wings(concept.lift))
            } else if OF_DRIVE.contains(&name) {
                Some(Self::Drives(concept.motors))
            } else if OF_VEE_TAIL.contains(&name) {
                (concept.tail == TailShape::Vee).then_some(Self::Tails(concept.tail))
            } else {
                Some(Self::All)
            }
        };
        let separate: BTreeSet<Self> = concepts.iter().filter_map(affects).collect();
        separate.into_iter()
    }

    fn includes(self, concept: Concept) -> bool {
        match self {
            Self::All => true,
            Self::Wings(lift) => concept.lift == lift,
            Self::Drives(motors) => concept.motors == motors,
            Self::Tails(tail) => concept.tail == tail,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fixtures::models;

    /// A name that no model has would quietly count its input as common to all concepts.
    #[test]
    fn inputs_with_separate_errors_are_in_the_models() {
        let models = models();
        let aerodynamics = models.aerodynamics.constants();
        for name in OF_AIRFOIL.iter().chain(&OF_VEE_TAIL) {
            assert!(
                aerodynamics.uncertain().any(|known| known == *name),
                "{name}"
            );
        }
        let power = models.power.constants();
        for name in OF_DRIVE {
            assert!(power.uncertain().any(|known| known == name), "{name}");
        }
    }
}
