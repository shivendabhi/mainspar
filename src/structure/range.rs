//! The 90% range of a mass list.

use crate::mass::{Basis, MassList};
use crate::material::{Bound, Estimate, Properties, PropertyError};

/// Evaluates `model`, then gives each calculated line and the total a 90% range.
/// Lines with a source keep it, but the total still counts how they move.
///
/// Each uncertain property moves alone to each end of its range. The changes
/// combine as the root of the sum of squares, because the properties are
/// independent of each other. A property that several parts share moves them
/// all together.
pub fn mass_range<E: From<PropertyError>>(
    properties: &Properties,
    model: impl Fn(&Properties) -> Result<MassList<f64>, E>,
) -> Result<(MassList<f64>, Estimate), E> {
    let mut list = model(properties)?;
    let mut lines = vec![Spread::default(); list.items.len()];
    let mut whole = Spread::default();
    for name in properties.uncertain() {
        for bound in [Bound::Low, Bound::High] {
            let moved = model(&properties.shifted(name, bound, 1.0)?)?;
            whole.add(moved.total() - list.total());
            for (spread, (item, nominal)) in
                lines.iter_mut().zip(moved.items.iter().zip(&list.items))
            {
                spread.add(item.mass - nominal.mass);
            }
        }
    }
    for (item, spread) in list.items.iter_mut().zip(&lines) {
        let range = spread.around(item.mass);
        if item.basis == Basis::Calculated && range.low < range.high {
            item.basis = Basis::Assumed {
                low: range.low,
                high: range.high,
            };
        }
    }
    let total = whole.around(list.total());
    Ok((list, total))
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mass::MassItem;

    fn properties() -> Properties {
        let mut properties = Properties::parse("").unwrap();
        for (name, low, high) in [("a", 7.0, 13.0), ("b", 6.0, 14.0), ("exact", 10.0, 10.0)] {
            let estimate = Estimate {
                value: 10.0,
                low,
                high,
            };
            properties.insert(name.to_owned(), estimate).unwrap();
        }
        properties
    }

    fn list(masses: &[f64]) -> MassList<f64> {
        let item = |&mass: &f64| MassItem {
            name: "part".into(),
            mass,
            position: [0.0; 3],
            basis: Basis::Calculated,
        };
        MassList {
            items: masses.iter().map(item).collect(),
        }
    }

    #[test]
    fn independent_ranges_combine_as_a_root_sum_square() {
        let (items, total) = mass_range(&properties(), |p| {
            Ok::<_, PropertyError>(list(&[p.get("a")?, p.get("b")?, p.get("exact")?]))
        })
        .unwrap();
        assert_eq!((total.value, total.low, total.high), (30.0, 25.0, 35.0));
        assert_eq!(
            items.items[0].basis,
            Basis::Assumed {
                low: 7.0,
                high: 13.0
            }
        );
        assert_eq!(items.items[2].basis, Basis::Calculated);
    }

    #[test]
    fn a_shared_property_moves_its_parts_together() {
        let (_, total) = mass_range(&properties(), |p| {
            Ok::<_, PropertyError>(list(&[p.get("a")?, p.get("a")?]))
        })
        .unwrap();
        assert_eq!((total.low, total.high), (14.0, 26.0));
    }
}
