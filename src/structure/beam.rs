//! Shear, bending, and deflection of a lifting surface.

use crate::Scalar;
use crate::design::Surface;

const STRIPS: usize = 40;

/// Loads at one distance from the root, for one side of the surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Station<T> {
    /// 0 at the root and 1 at the tip.
    pub fraction: f64,
    pub shear: T,
    pub moment: T,
}

/// Bending loads on one half of a surface, from root to tip.
///
/// The lift per span is Schrenk's approximation: the mean of an ellipse and the
/// chord distribution. The surface's own weight is ignored, which overstates
/// the moment slightly.
#[derive(Debug, Clone, PartialEq)]
pub struct HalfSpan<T> {
    pub length: T,
    pub stations: Vec<Station<T>>,
}

impl<T: Scalar> HalfSpan<T> {
    /// `load` is the lift on both halves together.
    pub fn new(surface: &Surface<T>, load: T) -> Self {
        let length = surface.span * 0.5;
        let half_load = load * 0.5;
        let strip = 1.0 / STRIPS as f64;
        let mut stations = vec![
            Station {
                fraction: 1.0,
                shear: T::from(0.0),
                moment: T::from(0.0),
            };
            STRIPS + 1
        ];
        for i in (0..STRIPS).rev() {
            let inner = i as f64 * strip;
            let outer = (i + 1) as f64 * strip;
            let ellipse_share = ellipse_area(outer) - ellipse_area(inner);
            let chord_share =
                surface.chord_at((inner + outer) * 0.5) / surface.mean_chord() * strip;
            let strip_load = (chord_share + ellipse_share) * half_load * 0.5;
            let beyond = stations[i + 1];
            stations[i] = Station {
                fraction: inner,
                shear: beyond.shear + strip_load,
                moment: beyond.moment + (beyond.shear + strip_load * 0.5) * length * strip,
            };
        }
        Self { length, stations }
    }

    pub fn root_moment(&self) -> T {
        self.stations[0].moment
    }

    /// Integral of `f` along one half, from the root to `end` as a fraction.
    pub fn integrate(&self, end: f64, f: impl Fn(&Station<T>) -> T) -> T {
        self.stations
            .windows(2)
            .filter(|pair| pair[0].fraction < end)
            .map(|pair| {
                let strip = pair[1].fraction - pair[0].fraction;
                let covered = ((end - pair[0].fraction) / strip).min(1.0);
                let (inner, outer) = (f(&pair[0]), f(&pair[1]));
                let mean = inner + (outer - inner) * covered * 0.5;
                mean * self.length * strip * covered
            })
            .sum()
    }

    /// Tip deflection. `stiffness` gives EI at a station.
    pub fn tip_deflection(&self, stiffness: impl Fn(&Station<T>) -> T) -> T {
        self.integrate(1.0, |station| {
            // A part sized for no load has no stiffness, and it does not bend.
            if station.moment <= 0.0 {
                return T::from(0.0);
            }
            station.moment / stiffness(station) * self.length * (1.0 - station.fraction)
        })
    }
}

/// Share of a quarter ellipse's area between the root and `fraction`.
fn ellipse_area(fraction: f64) -> f64 {
    let area = (fraction * (1.0 - fraction * fraction).sqrt() + fraction.asin()) / 2.0;
    area / std::f64::consts::FRAC_PI_4
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rectangular_wing() -> HalfSpan<f64> {
        let surface = Surface {
            span: 2.0,
            root_chord: 0.2,
            tip_chord: 0.2,
            thickness_ratio: 0.12,
        };
        HalfSpan::new(&surface, 200.0)
    }

    #[test]
    fn root_loads_match_hand_calculation() {
        // Each half carries 100 N over 1 m. The centroid of a uniform load is at
        // 0.5 m and of an ellipse at 4 / (3 pi) = 0.4244 m. Their mean is 0.4622 m.
        let half = rectangular_wing();
        assert!((half.stations[0].shear - 100.0).abs() < 1e-9);
        assert!((half.root_moment() - 46.22).abs() < 0.01);
    }

    #[test]
    fn integral_can_stop_inside_a_strip() {
        // The integral of x from 0 to 0.41 m.
        let area = rectangular_wing().integrate(0.41, |station| station.fraction);
        assert!((area - 0.08405).abs() < 1e-12, "{area}");
    }

    #[test]
    fn deflection_matches_hand_calculation() {
        // Uniform half: q L^4 / 8 = 12.5 for q = 100 N/m and L = 1 m. For the
        // elliptic half, a load P at distance a from the root deflects the tip by
        // P a^2 (3 L - a) / 6. Integrated over the ellipse with P = 100 N, using the
        // mean of a^2 = 1/4 and of a^3 = 8 / (15 pi), that is
        // 100 (3/4 - 0.16977) / 6 = 9.671. With EI = 1000 N m2 the mean of the two
        // is 11.085 mm.
        let half = rectangular_wing();
        let deflection = half.tip_deflection(|_| 1000.0);
        assert!((deflection - 11.085e-3).abs() < 0.01e-3, "{deflection}");
    }
}
