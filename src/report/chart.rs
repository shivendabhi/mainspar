//! The charts, as SVG. Every number in them is also in a table with its basis.

use std::fmt::Write;

use super::figure::{Figure, escaped};
use crate::material::Estimate;
use crate::study::Trade;

/// Part of the page that data takes up in one direction, and the values at its ends.
struct Axis {
    from: f64,
    to: f64,
    low: f64,
    high: f64,
    ticks: Vec<f64>,
}

impl Axis {
    /// `from` and `to` are places on the page. The ends move out to round values.
    fn new(from: f64, to: f64, low: f64, high: f64) -> Self {
        /// About how many steps to have.
        const STEPS: f64 = 5.0;
        let rough = ((high - low) / STEPS).max(f64::MIN_POSITIVE);
        let power = 10f64.powf(rough.log10().floor());
        let step = [1.0, 2.0, 5.0, 10.0]
            .map(|factor| factor * power)
            .into_iter()
            .find(|step| *step >= rough * 0.999)
            .unwrap_or(rough);
        let (first, last) = ((low / step).floor(), (high / step).ceil());
        let count = (last - first) as usize;
        Self {
            from,
            to,
            low: first * step,
            high: last * step,
            ticks: (0..=count).map(|i| (first + i as f64) * step).collect(),
        }
    }

    fn at(&self, value: f64) -> f64 {
        self.from + (self.to - self.from) * (value - self.low) / (self.high - self.low)
    }
}

fn number(value: f64) -> String {
    Figure::calculated(value, "").plain()
}

/// Text in a chart does not wrap, so a long name would run off the page.
fn shortened(name: &str) -> String {
    const LONGEST: usize = 60;
    if name.chars().count() <= LONGEST {
        return name.to_owned();
    }
    let start: String = name.chars().take(LONGEST - 1).collect();
    format!("{start}…")
}

/// The takeoff mass of each concept as a dot, on a line over its range. A range without
/// an upper end runs off the chart.
pub(super) fn ranges(rows: &[(&str, Estimate)]) -> String {
    const WIDTH: f64 = 640.0;
    const ROW: f64 = 46.0;
    const TOP: f64 = 8.0;
    let ends = || {
        rows.iter()
            .flat_map(|(_, mass)| [mass.low, mass.value, mass.high])
            .filter(|end| end.is_finite())
    };
    let axis = Axis::new(
        12.0,
        WIDTH - 24.0,
        ends().fold(f64::INFINITY, f64::min),
        ends().fold(f64::NEG_INFINITY, f64::max),
    );
    let bottom = TOP + ROW * rows.len() as f64;
    let mut svg = format!(
        "<svg viewBox=\"0 0 {WIDTH} {}\" role=\"img\" aria-label=\"Takeoff mass of each \
         concept with its range\">",
        bottom + 40.0
    );
    for tick in &axis.ticks {
        let x = axis.at(*tick);
        let _ = write!(
            svg,
            "<line class=\"grid\" x1=\"{x:.1}\" x2=\"{x:.1}\" y1=\"{TOP}\" y2=\"{bottom}\"/>\
             <text class=\"tick\" x=\"{x:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{}</text>",
            bottom + 16.0,
            number(*tick)
        );
    }
    for (index, (name, mass)) in rows.iter().enumerate() {
        let top = TOP + ROW * index as f64;
        let y = top + 32.0;
        let (low, value) = (axis.at(mass.low), axis.at(mass.value));
        let high = if mass.high.is_finite() {
            axis.at(mass.high)
        } else {
            WIDTH
        };
        let label = escaped(&shortened(name));
        let name = escaped(name);
        let _ = write!(
            svg,
            "<g><title>{name}: {}, from {} to {}</title>\
             <rect class=\"hit\" x=\"0\" y=\"{top}\" width=\"{WIDTH}\" height=\"{ROW}\"/>\
             <text class=\"label\" x=\"12\" y=\"{:.1}\">{label}</text>\
             <line class=\"range\" x1=\"{low:.1}\" x2=\"{high:.1}\" y1=\"{y}\" y2=\"{y}\"/>\
             <circle class=\"dot s1\" cx=\"{value:.1}\" cy=\"{y}\" r=\"5\"/></g>",
            Figure::calculated(mass.value, "kg").plain(),
            number(mass.low),
            if mass.high.is_finite() {
                number(mass.high)
            } else {
                "no upper end".to_owned()
            },
            top + 18.0,
        );
    }
    let _ = write!(
        svg,
        "<text class=\"tick\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">takeoff mass, \
         kg</text></svg>",
        WIDTH / 2.0,
        bottom + 34.0
    );
    svg
}

/// Takeoff mass against one number of the mission, with one line for each concept.
pub(super) fn trade(trade: &Trade, masses: (f64, f64)) -> String {
    const WIDTH: f64 = 340.0;
    const HEIGHT: f64 = 250.0;
    let (first, last) = (trade.values[0], trade.values[trade.values.len() - 1]);
    let x = Axis {
        from: 40.0,
        to: WIDTH - 28.0,
        low: first,
        high: last,
        ticks: vec![first, trade.value, last],
    };
    let y = Axis::new(HEIGHT - 42.0, 10.0, masses.0, masses.1);
    let mut svg = format!(
        "<svg viewBox=\"0 0 {WIDTH} {HEIGHT}\" role=\"img\" aria-label=\"Takeoff mass \
         against {}\">",
        trade.name
    );
    for tick in &y.ticks {
        let place = y.at(*tick);
        let _ = write!(
            svg,
            "<line class=\"grid\" x1=\"{}\" x2=\"{}\" y1=\"{place:.1}\" y2=\"{place:.1}\"/>\
             <text class=\"tick\" x=\"30\" y=\"{:.1}\" text-anchor=\"end\">{}</text>",
            x.from,
            x.to,
            place + 4.0,
            number(*tick)
        );
    }
    for tick in &x.ticks {
        let _ = write!(
            svg,
            "<text class=\"tick\" x=\"{:.1}\" y=\"{}\" text-anchor=\"middle\">{}</text>",
            x.at(*tick),
            HEIGHT - 24.0,
            number(*tick)
        );
    }
    let here = x.at(trade.value);
    let _ = write!(
        svg,
        "<line class=\"brief\" x1=\"{here:.1}\" x2=\"{here:.1}\" y1=\"{}\" y2=\"{}\"/>\
         <text class=\"tick\" x=\"{:.1}\" y=\"{}\" text-anchor=\"middle\">{}, {}</text>",
        y.to,
        y.from,
        (x.from + x.to) / 2.0,
        HEIGHT - 6.0,
        trade.name,
        trade.unit
    );
    for (index, curve) in trade.curves.iter().enumerate() {
        let points: Vec<_> = trade
            .values
            .iter()
            .zip(&curve.masses)
            .map(|(value, mass)| mass.map(|mass| (*value, mass)))
            .collect();
        // A line stops where a concept has no aircraft.
        for run in points.split(Option::is_none) {
            let line: Vec<String> = run
                .iter()
                .flatten()
                .map(|(value, mass)| format!("{:.1},{:.1}", x.at(*value), y.at(*mass)))
                .collect();
            let _ = write!(
                svg,
                "<polyline class=\"line s{}\" points=\"{}\"/>",
                index + 1,
                line.join(" ")
            );
        }
        for (value, mass) in points.into_iter().flatten() {
            let (cx, cy) = (x.at(value), y.at(mass));
            let _ = write!(
                svg,
                "<g><title>{}: {} at {} {}</title>\
                 <circle class=\"hit\" cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"10\"/>\
                 <circle class=\"dot s{}\" cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"4\"/></g>",
                escaped(&curve.concept),
                Figure::calculated(mass, "kg").plain(),
                number(value),
                trade.unit,
                index + 1
            );
        }
    }
    svg.push_str("</svg>");
    svg
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_axis_ends_at_round_values_around_the_data() {
        let axis = Axis::new(0.0, 100.0, 5.31, 13.05);
        assert_eq!(axis.ticks, [4.0, 6.0, 8.0, 10.0, 12.0, 14.0]);
        assert_eq!(axis.at(9.0), 50.0);
    }
}
