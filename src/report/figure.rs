//! A number on the page. It cannot be printed without its basis.

use std::fmt;

use crate::mass::{Basis, SourceId};
use crate::material::Estimate;

/// A number with its unit, as the page prints it.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Figure {
    /// Rounded as printed, so that a reader who starts from the page gets the same results.
    pub value: f64,
    decimals: usize,
    unit: &'static str,
    basis: Basis,
}

impl Figure {
    /// Rounds to four significant digits. A number from a source keeps its own digits, up
    /// to where a conversion between units leaves noise.
    pub fn new(value: f64, unit: &'static str, basis: Basis) -> Self {
        let digits: i32 = match basis {
            Basis::Sourced(_) => 8,
            Basis::Calculated | Basis::Assumed { .. } => 4,
        };
        let size = if value == 0.0 || !value.is_finite() {
            0
        } else {
            value.abs().log10().floor() as i32
        };
        let decimals = usize::try_from(digits - 1 - size).unwrap_or(0);
        let rounded = round(value, decimals);
        // Zeros at the end say nothing about a number that is given.
        let needed = (0..decimals)
            .find(|&fewer| round(value, fewer) == rounded)
            .unwrap_or(decimals);
        Self {
            value: rounded,
            decimals: needed,
            unit,
            basis,
        }
    }

    pub fn calculated(value: f64, unit: &'static str) -> Self {
        Self::new(value, unit, Basis::Calculated)
    }

    pub fn sourced(value: f64, unit: &'static str, source: &str) -> Self {
        Self::new(value, unit, Basis::Sourced(SourceId(source.to_owned())))
    }

    pub fn estimated(estimate: Estimate, unit: &'static str) -> Self {
        let Estimate { value, low, high } = estimate;
        Self::new(value, unit, Basis::Assumed { low, high })
    }

    /// A fixed number of decimals, for columns of numbers that belong together.
    pub fn decimals(mut self, decimals: usize) -> Self {
        self.value = round(self.value, decimals);
        self.decimals = decimals;
        self
    }

    /// The number and its unit, without the basis. Only for labels inside a chart, whose
    /// numbers are all in a table with their basis too.
    pub fn plain(&self) -> String {
        let number = grouped(self.value, self.decimals);
        match self.unit {
            "" => number,
            "%" => format!("{number}%"),
            unit => format!("{number} {unit}"),
        }
    }
}

impl fmt::Display for Figure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (mark, explanation) = match &self.basis {
            Basis::Calculated => ("C", "Calculated by the models".to_owned()),
            Basis::Sourced(SourceId(source)) => ("S", format!("Source: {source}")),
            Basis::Assumed { low, high } => {
                let end = |value| Self::calculated(value, self.unit).plain();
                let range = format!("Estimate, from {} to {}", end(*low), end(*high));
                ("E", range)
            }
        };
        write!(
            f,
            "<span class=\"figure\" title=\"{}\">{}<small>{mark}</small></span>",
            escaped(&explanation),
            self.plain()
        )
    }
}

fn round(value: f64, decimals: usize) -> f64 {
    let rounded = format!("{value:.decimals$}").parse().unwrap_or(value);
    // Without this, a small negative number prints as -0.
    if rounded == 0.0 { 0.0 } else { rounded }
}

/// With a comma between thousands from 10,000 up.
fn grouped(value: f64, decimals: usize) -> String {
    let text = format!("{value:.decimals$}");
    if value.abs() < 10_000.0 || !value.is_finite() {
        return text;
    }
    let (sign, digits) = text
        .strip_prefix('-')
        .map_or(("", &*text), |digits| ("-", digits));
    let (whole, rest) = digits.split_at(digits.find('.').unwrap_or(digits.len()));
    let groups: Vec<&str> = whole
        .as_bytes()
        .rchunks(3)
        .rev()
        .map(|group| std::str::from_utf8(group).expect("digits are ASCII"))
        .collect();
    format!("{sign}{}{rest}", groups.join(","))
}

/// Text that is safe between tags and inside quotes.
pub(super) fn escaped(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_print_with_four_digits_and_no_empty_zeros() {
        let print = |value| Figure::calculated(value, "kg").plain();
        assert_eq!(print(7.0123), "7.012 kg");
        assert_eq!(print(0.0098768), "0.009877 kg");
        assert_eq!(print(2.0), "2 kg");
        assert_eq!(print(123_456.7), "123,457 kg");
        assert_eq!(print(-12_345.0), "-12,345 kg");
        assert_eq!(print(0.0), "0 kg");
        assert_eq!(
            Figure::calculated(-0.001, "kg").decimals(2).plain(),
            "0.00 kg"
        );
    }

    #[test]
    fn a_number_from_a_source_keeps_its_digits() {
        let print = |value| Figure::sourced(value, "K", "brief").plain();
        assert_eq!(print(288.15), "288.15 K");
        assert_eq!(print(10.0049), "10.0049 K");
        assert_eq!(print(0.1 + 0.2), "0.3 K");
    }

    #[test]
    fn a_source_cannot_break_the_page() {
        let figure = Figure::sourced(1.0, "kg", "\"><script>");
        assert!(!figure.to_string().contains("<script>"));
    }
}
