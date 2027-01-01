//! Material and allowance numbers, each with a source and a 90% range.

use std::collections::BTreeMap;

use serde::Deserialize;
use thiserror::Error;

/// A value that lies between `low` and `high` with 90% confidence.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Estimate {
    pub value: f64,
    pub low: f64,
    pub high: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bound {
    Low,
    High,
}

#[derive(Debug, Clone, PartialEq, Error)]
pub enum PropertyError {
    #[error("no property is named `{0}`")]
    Unknown(String),
    #[error("`{0}` needs finite numbers with low <= value <= high")]
    Unordered(String),
    #[error("{0}")]
    Syntax(#[from] toml::de::Error),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    value: f64,
    low: f64,
    high: f64,
    unit: String,
    source: String,
}

/// A number that a model reads, and where it comes from.
#[derive(Debug, Clone, PartialEq)]
pub struct Property {
    pub estimate: Estimate,
    pub unit: String,
    pub source: String,
}

/// Named numbers that the models read, such as `balsa.density`.
#[derive(Debug, Clone, PartialEq)]
pub struct Properties(BTreeMap<String, Property>);

impl Properties {
    /// The sourced properties in `data/materials.toml`.
    pub fn standard() -> Self {
        Self::parse(include_str!("../data/materials.toml"))
            .expect("data/materials.toml is checked by a test")
    }

    /// Reads a table of groups, each a table of properties.
    pub fn parse(text: &str) -> Result<Self, PropertyError> {
        let groups: BTreeMap<String, BTreeMap<String, Entry>> = toml::from_str(text)?;
        let mut properties = Self(BTreeMap::new());
        for (group, entries) in groups {
            for (name, entry) in entries {
                let property = Property {
                    estimate: Estimate {
                        value: entry.value,
                        low: entry.low,
                        high: entry.high,
                    },
                    unit: entry.unit,
                    source: entry.source,
                };
                properties.put(format!("{group}.{name}"), property)?;
            }
        }
        Ok(properties)
    }

    /// Adds a property, or replaces the one with the same name and gives it back. The user is the
    /// source of the new one. No model reads a new name, so `None` can mean that `name` has a
    /// mistake.
    pub fn insert(
        &mut self,
        name: String,
        estimate: Estimate,
    ) -> Result<Option<Property>, PropertyError> {
        let unit = self
            .0
            .get(&name)
            .map_or_else(String::new, |known| known.unit.clone());
        let source = "Given by the user".to_owned();
        self.put(
            name,
            Property {
                estimate,
                unit,
                source,
            },
        )
    }

    fn put(&mut self, name: String, property: Property) -> Result<Option<Property>, PropertyError> {
        let Estimate { value, low, high } = property.estimate;
        let finite = [value, low, high].iter().all(|number| number.is_finite());
        if !(finite && low <= value && value <= high) {
            return Err(PropertyError::Unordered(name));
        }
        Ok(self.0.insert(name, property))
    }

    /// The value of a property with its range.
    pub fn estimate(&self, name: &str) -> Result<Estimate, PropertyError> {
        self.0
            .get(name)
            .map(|property| property.estimate)
            .ok_or_else(|| PropertyError::Unknown(name.to_owned()))
    }

    /// A property with its range, unit, and source.
    pub fn property(&self, name: &str) -> Option<&Property> {
        self.0.get(name)
    }

    pub fn get(&self, name: &str) -> Result<f64, PropertyError> {
        Ok(self.estimate(name)?.value)
    }

    /// Every name and its value.
    pub fn values(&self) -> impl Iterator<Item = (&str, f64)> {
        let pairs = self.0.iter();
        pairs.map(|(name, property)| (name.as_str(), property.estimate.value))
    }

    /// Names of the properties whose range has a width.
    pub fn uncertain(&self) -> impl Iterator<Item = &str> {
        self.0
            .iter()
            .filter(|(_, property)| property.estimate.low < property.estimate.high)
            .map(|(name, _)| name.as_str())
    }

    /// The same properties, with one moved a `share` of the way to an end of its range.
    pub fn shifted(&self, name: &str, bound: Bound, share: f64) -> Result<Self, PropertyError> {
        let mut properties = self.clone();
        let estimate = &mut properties
            .0
            .get_mut(name)
            .ok_or_else(|| PropertyError::Unknown(name.to_owned()))?
            .estimate;
        let end = match bound {
            Bound::Low => estimate.low,
            Bound::High => estimate.high,
        };
        estimate.value += (end - estimate.value) * share;
        Ok(properties)
    }
}

/// Sums of squared changes, downwards and upwards.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Spread {
    below: f64,
    above: f64,
}

impl Spread {
    pub(crate) fn add(&mut self, change: f64) {
        if change < 0.0 {
            self.below += change * change;
        } else {
            self.above += change * change;
        }
    }

    pub(crate) fn around(&self, value: f64) -> Estimate {
        Estimate {
            value,
            low: value - self.below.sqrt(),
            high: value + self.above.sqrt(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Solid {
    pub density: f64,
    pub modulus: f64,
    /// The stress that the material reaches at ultimate load.
    pub strength: f64,
}

impl Solid {
    /// Reads `<name>.density`, `<name>.modulus`, and `<name>.strength`.
    pub fn named(name: &str, properties: &Properties) -> Result<Self, PropertyError> {
        Ok(Self {
            density: properties.get(&format!("{name}.density"))?,
            modulus: properties.get(&format!("{name}.modulus"))?,
            strength: properties.get(&format!("{name}.strength"))?,
        })
    }
}

/// Mass per square metre of a sheet, fabric, or stack of them.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Layup {
    pub areal_mass: f64,
}

impl Layup {
    pub fn sheet(density: f64, thickness: f64) -> Self {
        Self {
            areal_mass: density * thickness,
        }
    }

    /// Fabric with its resin. `resin_ratio` is resin mass divided by fibre mass.
    pub fn fabric(fibre_areal_mass: f64, resin_ratio: f64) -> Self {
        Self {
            areal_mass: fibre_areal_mass * (1.0 + resin_ratio),
        }
    }
}

impl std::ops::Add for Layup {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Self {
            areal_mass: self.areal_mass + other.areal_mass,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_properties_parse() {
        Properties::parse(include_str!("../data/materials.toml")).unwrap();
    }

    #[test]
    fn a_shift_moves_one_property_to_its_bound() {
        let text = r#"
            [balsa]
            density = { value = 140, low = 96, high = 192, unit = "kg/m3", source = "test" }
            modulus = { value = 3e9, low = 3e9, high = 3e9, unit = "Pa", source = "test" }
        "#;
        let properties = Properties::parse(text).unwrap();
        assert_eq!(
            properties.uncertain().collect::<Vec<_>>(),
            ["balsa.density"]
        );
        let heavy = properties
            .shifted("balsa.density", Bound::High, 1.0)
            .unwrap();
        assert_eq!(heavy.get("balsa.density"), Ok(192.0));
        assert_eq!(heavy.get("balsa.modulus"), Ok(3e9));
        assert_eq!(properties.get("balsa.density"), Ok(140.0));
    }

    #[test]
    fn a_value_outside_its_range_is_rejected() {
        let text = r#"
            [film]
            areal_mass = { value = 5, low = 6, high = 7, unit = "kg/m2", source = "test" }
        "#;
        assert_eq!(
            Properties::parse(text),
            Err(PropertyError::Unordered("film.areal_mass".to_owned()))
        );
    }

    #[test]
    fn fabric_mass_includes_resin() {
        // 200 g/m2 of fibre at equal resin mass, over 1 mm of 60 kg/m3 foam.
        let layup = Layup::fabric(0.200, 1.0) + Layup::sheet(60.0, 0.001);
        assert!((layup.areal_mass - 0.460).abs() < 1e-12);
    }
}
