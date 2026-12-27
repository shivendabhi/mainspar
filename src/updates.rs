//! Known masses that replace calculated ones while a design still changes.
//!
//! A known mass belongs to the design that it was weighed or drawn for. When the
//! optimizer changes that design, the known mass changes in the same proportion as
//! the calculated one.

use thiserror::Error;

use crate::Scalar;
use crate::mass::{Basis, MassItem, MassList, SourceId};

/// A mass from a scale, a CAD model, or a data sheet.
#[derive(Debug, Clone, PartialEq)]
pub struct KnownMass {
    /// One line, such as `wing spar`, or every line of a component, such as `wing`.
    pub part: String,
    pub mass: f64,
    pub source: SourceId,
}

#[derive(Debug, Clone, PartialEq, Error)]
pub enum UpdateError {
    #[error("the mass list has nothing named `{0}`")]
    NoSuchPart(String),
    #[error("`{0}` has a line whose mass another update already gives")]
    GivenTwice(String),
    #[error("`{0}` is already a known mass. Give the calculated list, without updates")]
    NotCalculated(String),
    #[error("the mass of `{0}` must be a positive number")]
    NotAMass(String),
}

/// Known masses, each as a ratio to the calculated mass of the same part.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MassUpdates(Vec<Update>);

#[derive(Debug, Clone, PartialEq)]
struct Update {
    known: KnownMass,
    /// Calculated mass of the part in the design that the known mass belongs to.
    calculated: f64,
}

impl MassUpdates {
    /// `calculated` is the list, without updates, of the design that the known masses belong
    /// to. [`Sized::calculated`](crate::design::Sized::calculated) holds it.
    pub fn new(calculated: &MassList<f64>, known: Vec<KnownMass>) -> Result<Self, UpdateError> {
        let mut given = vec![false; calculated.items.len()];
        let mut updates = Vec::new();
        for known in known {
            if !(known.mass.is_finite() && known.mass > 0.0) {
                return Err(UpdateError::NotAMass(known.part));
            }
            let mut mass = 0.0;
            for (item, given) in calculated.items.iter().zip(&mut given) {
                if known.covers(item) {
                    if std::mem::replace(given, true) {
                        return Err(UpdateError::GivenTwice(known.part));
                    }
                    if matches!(item.basis, Basis::Sourced(_)) {
                        return Err(UpdateError::NotCalculated(known.part));
                    }
                    mass += item.mass;
                }
            }
            if mass <= 0.0 {
                return Err(UpdateError::NoSuchPart(known.part));
            }
            updates.push(Update {
                known,
                calculated: mass,
            });
        }
        Ok(Self(updates))
    }

    /// Replaces the lines of each updated part with one line for the whole part.
    ///
    /// An update whose part is not in `list` does nothing, so that one set of
    /// updates can serve concepts with different parts.
    pub fn apply<T: Scalar>(&self, mut list: MassList<T>) -> MassList<T> {
        for Update { known, calculated } in &self.0 {
            let Some(first) = list.items.iter().position(|item| known.covers(item)) else {
                continue;
            };
            let (part, others): (Vec<_>, Vec<_>) =
                list.items.into_iter().partition(|item| known.covers(item));
            let part = MassList { items: part };
            list.items = others;
            let Some(position) = part.centre_of_gravity() else {
                continue;
            };
            let item = MassItem {
                name: known.part.clone().into(),
                mass: part.total() / *calculated * known.mass,
                position,
                basis: Basis::Sourced(known.source.clone()),
            };
            list.items.insert(first, item);
        }
        list
    }
}

impl KnownMass {
    fn covers<T>(&self, item: &MassItem<T>) -> bool {
        item.name
            .0
            .strip_prefix(self.part.as_str())
            .is_some_and(|rest| rest.is_empty() || rest.starts_with(' '))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn list(items: &[(&'static str, f64, f64)]) -> MassList<f64> {
        MassList {
            items: items
                .iter()
                .map(|&(name, mass, x)| MassItem {
                    name: name.into(),
                    mass,
                    position: [x, 0.0, 0.0],
                    basis: Basis::Calculated,
                })
                .collect(),
        }
    }

    fn known(part: &str, mass: f64) -> KnownMass {
        KnownMass {
            part: part.to_owned(),
            mass,
            source: SourceId("scale".to_owned()),
        }
    }

    fn calculated() -> MassList<f64> {
        list(&[
            ("wing spar", 1.0, 0.0),
            ("wing skin", 3.0, 1.0),
            ("wingtip lights", 0.1, 0.0),
            ("boom", 0.5, 2.0),
        ])
    }

    #[test]
    fn a_component_becomes_one_line_with_the_known_mass() {
        let updates = MassUpdates::new(&calculated(), vec![known("wing", 5.0)]).unwrap();
        let updated = updates.apply(calculated());
        let names: Vec<_> = updated.items.iter().map(|item| &*item.name.0).collect();
        assert_eq!(names, ["wing", "wingtip lights", "boom"]);
        assert_eq!(updated.items[0].mass, 5.0);
        assert_eq!(updated.items[0].position, [0.75, 0.0, 0.0]);
        assert_eq!(
            updated.items[0].basis,
            Basis::Sourced(SourceId("scale".to_owned()))
        );
    }

    #[test]
    fn a_known_mass_grows_with_the_calculated_one() {
        let updates = MassUpdates::new(&calculated(), vec![known("boom", 0.6)]).unwrap();
        let larger = updates.apply(list(&[("boom", 1.0, 2.0)]));
        assert_eq!(larger.items[0].mass, 1.2);
    }

    #[test]
    fn an_update_for_a_part_that_a_concept_lacks_does_nothing() {
        let updates = MassUpdates::new(&calculated(), vec![known("boom", 0.6)]).unwrap();
        let without_boom = list(&[("wing spar", 1.0, 0.0)]);
        assert_eq!(updates.apply(without_boom.clone()), without_boom);
    }

    #[test]
    fn wrong_updates_are_errors() {
        let error = |known| MassUpdates::new(&calculated(), known).unwrap_err();
        assert_eq!(
            error(vec![known("rudder", 1.0)]),
            UpdateError::NoSuchPart("rudder".to_owned())
        );
        assert_eq!(
            error(vec![known("wing", 1.0), known("wing spar", 1.0)]),
            UpdateError::GivenTwice("wing spar".to_owned())
        );
        for mass in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                error(vec![known("boom", mass)]),
                UpdateError::NotAMass("boom".to_owned())
            );
        }
    }

    #[test]
    fn an_updated_list_cannot_start_new_updates() {
        let calculated = list(&[("boom", 0.2, 1.0)]);
        let updates = MassUpdates::new(&calculated, vec![known("boom", 0.3)]).unwrap();
        let updated = updates.apply(calculated);
        assert_eq!(
            MassUpdates::new(&updated, vec![known("boom", 0.4)]),
            Err(UpdateError::NotCalculated("boom".to_owned()))
        );
    }
}
