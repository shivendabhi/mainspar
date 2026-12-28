//! The mass list. The aircraft mass is the sum of its lines and nothing else.

use serde::Serialize;
use std::borrow::Cow;

use crate::Scalar;

/// A component, or a component and one of its parts, such as `wing spar`.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub struct PartName(pub Cow<'static, str>);

impl From<&'static str> for PartName {
    fn from(name: &'static str) -> Self {
        Self(Cow::Borrowed(name))
    }
}

impl From<String> for PartName {
    fn from(name: String) -> Self {
        Self(Cow::Owned(name))
    }
}

/// Names the file or document that states a mass.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub struct SourceId(pub String);

/// Where a mass came from.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub enum Basis {
    Calculated,
    Sourced(SourceId),
    /// The mass lies between `low` and `high`, in kilograms, with 90% confidence.
    Assumed {
        low: f64,
        high: f64,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MassItem<T> {
    pub name: PartName,
    pub mass: T,
    /// From the nose: x aft, y to the right, z up.
    pub position: [T; 3],
    pub basis: Basis,
}

impl<T> MassItem<T> {
    /// A line that a model works out.
    pub fn calculated(name: impl Into<PartName>, mass: T, position: [T; 3]) -> Self {
        Self {
            name: name.into(),
            mass,
            position,
            basis: Basis::Calculated,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MassList<T> {
    pub items: Vec<MassItem<T>>,
}

impl<T: Scalar> MassList<T> {
    pub fn total(&self) -> T {
        self.items.iter().map(|item| item.mass).sum()
    }

    /// Centre of gravity. `None` when the list has no mass.
    pub fn centre_of_gravity(&self) -> Option<[T; 3]> {
        let total = self.total();
        if total <= 0.0 {
            return None;
        }
        Some(std::array::from_fn(|axis| {
            let moment: T = self
                .items
                .iter()
                .map(|item| item.mass * item.position[axis])
                .sum();
            moment / total
        }))
    }

    /// Where along x the lines named `name` put the centre of gravity of the list at
    /// `centre`. The list needs a line of that name with mass.
    pub fn x_that_balances(&self, name: &str, centre: T) -> T {
        let (mut mass, mut moment) = (T::from(0.0), T::from(0.0));
        for item in &self.items {
            if item.name.0 == name {
                mass += item.mass;
            } else {
                moment += item.mass * item.position[0];
            }
        }
        (self.total() * centre - moment) / mass
    }

    /// Moves the lines named `name` along x.
    pub fn place(&mut self, name: &str, x: T) {
        for item in &mut self.items {
            if item.name.0 == name {
                item.position[0] = x;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn item(mass: f64, position: [f64; 3]) -> MassItem<f64> {
        MassItem {
            name: "part".into(),
            mass,
            position,
            basis: Basis::Calculated,
        }
    }

    #[test]
    fn list_sums_to_mass_and_centre_of_gravity() {
        let list = MassList {
            items: vec![item(1.0, [0.0, 0.0, 0.0]), item(3.0, [2.0, -0.4, 0.8])],
        };
        assert_eq!(list.total(), 4.0);
        let cg = list.centre_of_gravity().unwrap();
        for (got, want) in cg.iter().zip([1.5, -0.3, 0.6]) {
            assert!((got - want).abs() < 1e-12, "{got} is not {want}");
        }
    }

    /// 2 kg at x = 1 and 1 kg at x = 4 give 6 kg m. A centre of gravity at x = 2 with
    /// 5 kg needs 10 kg m, so the other 2 kg go to x = 2.
    #[test]
    fn one_part_balances_the_others() {
        let named = |name: &'static str, mass, x| MassItem {
            name: name.into(),
            ..item(mass, [x, 0.5, 0.0])
        };
        let mut list = MassList {
            items: vec![
                named("wing", 2.0, 1.0),
                named("battery", 1.5, 0.0),
                named("tail", 1.0, 4.0),
                named("battery", 0.5, 7.0),
            ],
        };
        let x = list.x_that_balances("battery", 2.0);
        assert_eq!(x, 2.0);
        list.place("battery", x);
        assert_eq!(list.centre_of_gravity().unwrap()[0], 2.0);
        assert_eq!(list.items[1].position, [2.0, 0.5, 0.0]);
        assert_eq!(list.items[3].position, [2.0, 0.5, 0.0]);
        assert_eq!(list.items[2].position, [4.0, 0.5, 0.0]);
    }

    #[test]
    fn empty_list_has_no_centre_of_gravity() {
        let list: MassList<f64> = MassList { items: vec![] };
        assert_eq!(list.centre_of_gravity(), None);
    }
}
