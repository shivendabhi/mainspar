//! The shape of an airfoil, and what the models need from it.

use std::f64::consts::PI;
use std::ops::Range;
use std::sync::{Arc, LazyLock};

use bora::{FittedAirfoil, KulfanParameters, Point2, input_index};
use serde::{Serialize, Serializer};

use crate::Scalar;
use crate::aero::{AeroError, outline};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flap {
    Up,
    /// A plain flap of 25% chord, 20 degrees down.
    Down,
}

/// Hinge of the plain flap, as a fraction of the chord.
pub(super) const FLAP_HINGE: f64 = 0.75;
/// Bora loses confidence at larger angles.
const FLAP_ANGLE: f64 = 20.0;

/// An airfoil that a wing, a tail, or a propeller blade can have.
#[derive(Debug, Clone, PartialEq)]
pub struct Airfoil {
    name: String,
    curves: Curves,
    /// Moment coefficient about the quarter chord for each unit of camber, nose up.
    pub(crate) moment_per_camber: f64,
    /// Area of the section, divided by thickness times chord.
    pub(crate) fullness: f64,
    /// Angle of attack without lift for each unit of camber, in radians.
    pub(super) zero_lift: f64,
    /// The greatest lift of this airfoil stands in where the model predicts more. A new shape
    /// has its tested start here.
    pub(super) lift_limit: Option<Arc<Airfoil>>,
    clean: Family,
    flapped: Family,
}

/// The camber line and the thickness along the chord.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Curves {
    /// NACA four-digit airfoils of any camber and thickness, with the greatest camber at 40% of
    /// the chord.
    Generic,
    /// One airfoil, as the smooth curves that Bora fits to its outline.
    Fitted {
        kulfan: KulfanParameters,
        camber: f64,
        thickness_ratio: f64,
    },
}

impl Airfoil {
    /// NACA four-digit airfoils. Sizing chooses their camber and thickness.
    pub fn generic() -> Arc<Self> {
        static GENERIC: LazyLock<Arc<Airfoil>> = LazyLock::new(|| {
            let airfoil = Airfoil::new("NACA four-digit".to_owned(), Curves::Generic);
            Arc::new(airfoil.expect("Bora can fit a NACA airfoil"))
        });
        GENERIC.clone()
    }

    /// One airfoil from the points of its outline, which go around it from the trailing edge. The
    /// chord line may lie at an angle, and have any length. [`Airfoil::from_dat`] reads a file.
    pub fn from_outline(name: &str, outline: &[Point2]) -> Result<Self, AeroError> {
        let kulfan = outline::fit(outline).map_err(|reason| AeroError::Outline {
            name: name.to_owned(),
            reason,
        })?;
        Self::new(name.to_owned(), Curves::fitted(kulfan))
    }

    fn new(name: String, curves: Curves) -> Result<Self, AeroError> {
        const PIECES: u32 = 1000;
        let middles = || (0..PIECES).map(|i| (f64::from(i) + 0.5) / f64::from(PIECES));
        // The terms of the slope of the camber line in the theory of thin airfoils, as a series in
        // the angle of a circle around the chord.
        let term = |order: f64| {
            let parts = middles().map(|part| {
                let angle = part * PI;
                curves.camber_slope(0.5 * (1.0 - angle.cos())) * (order * angle).cos()
            });
            parts.sum::<f64>() / f64::from(PIECES)
        };
        let [mean, first, second] = [term(0.0), 2.0 * term(1.0), 2.0 * term(2.0)];
        let height = middles().map(|x| 2.0 * curves.half_thickness(x));
        Ok(Self {
            name,
            moment_per_camber: 0.25 * PI * (second - first),
            zero_lift: mean - 0.5 * first,
            fullness: height.sum::<f64>() / f64::from(PIECES),
            lift_limit: None,
            clean: Family::fit(&curves, Flap::Up)?,
            flapped: Family::fit(&curves, Flap::Down)?,
            curves,
        })
    }

    /// The same airfoil, with no more greatest lift than `tested`, or than the limit of
    /// `tested` if it has one. `None` when one of them has no shape of its own.
    pub fn with_lift_limit(self, tested: Arc<Airfoil>) -> Option<Self> {
        self.proportions().and(tested.proportions())?;
        Some(Self {
            lift_limit: Some(tested.lift_limit.clone().unwrap_or(tested)),
            ..self
        })
    }

    pub(crate) fn without_lift_limit(self) -> Self {
        Self {
            lift_limit: None,
            ..self
        }
    }

    /// The airfoil with smooth changes to its camber line and to half of its thickness, or
    /// `None` for one without a shape of its own. `changes` are divided by chord. Each moves a
    /// wide part of the outline, from the front to the rear.
    pub(crate) fn reshaped(
        &self,
        name: &str,
        changes: &[f64; 8],
    ) -> Option<Result<Self, AeroError>> {
        let Curves::Fitted { mut kulfan, .. } = self.curves else {
            return None;
        };
        for (i, [camber, half]) in changes_to_weights(changes).into_iter().enumerate() {
            kulfan.upper_weights[i] += camber + half;
            kulfan.lower_weights[i] += camber - half;
        }
        Some(Self::new(name.to_owned(), Curves::fitted(kulfan)))
    }

    /// Points around an airfoil with a shape of its own, from the trailing edge over the top.
    pub fn outline(&self) -> Option<Vec<Point2>> {
        let [camber, thickness_ratio] = self.proportions()?;
        Some(self.curves.outline(camber, thickness_ratio, Flap::Up))
    }

    /// Heights of the upper and the lower side at a fraction of the chord, divided by chord.
    pub fn sides(&self, x: f64, camber: f64, thickness_ratio: f64) -> [f64; 2] {
        self.curves.sides(x, camber, thickness_ratio)
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Camber and thickness, both divided by chord, of an airfoil that has only one of each.
    pub fn proportions(&self) -> Option<[f64; 2]> {
        match self.curves {
            Curves::Generic => None,
            Curves::Fitted {
                camber,
                thickness_ratio,
                ..
            } => Some([camber, thickness_ratio]),
        }
    }

    /// The airfoil at one camber and thickness, both divided by chord, as Bora takes it.
    pub fn section<T: Scalar>(&self, camber: T, thickness_ratio: T, flap: Flap) -> Section<T> {
        let family = match flap {
            Flap::Up => &self.clean,
            Flap::Down => &self.flapped,
        };
        Section {
            camber,
            thickness_ratio,
            shape: family.shape(camber, thickness_ratio),
        }
    }

    /// Slope at a fraction of the chord, for a unit camber, of a camber line that gives a vortex
    /// lattice the lift and the moment of this airfoil.
    ///
    /// A few panels along the chord miss part of the moment of most camber lines. For a
    /// parabola they find the exact lift and `1 - 1 / panels^2` of the moment, so this is a
    /// parabola that is bent more by that much.
    pub(super) fn lattice_slope(&self, x: f64, panels: usize) -> f64 {
        let share = 1.0 - (panels as f64).powi(-2);
        let bend = -4.0 / PI * self.moment_per_camber / share;
        self.zero_lift + bend * (1.5 - 2.0 * x)
    }

    /// Fraction of the chord where the airfoil is thickest.
    pub(crate) fn thickest(&self) -> f64 {
        let places = (1..100).map(|i| f64::from(i) / 100.0);
        let height = |x: &f64| self.half_thickness(*x);
        places
            .max_by(|a, b| height(a).total_cmp(&height(b)))
            .expect("there are places along the chord")
    }

    /// Height of the camber line at a fraction of the chord, for a unit camber.
    pub(crate) fn camber_line(&self, x: f64) -> f64 {
        self.curves.camber_line(x)
    }

    /// Distance from the camber line to the surface at a fraction of the chord, for a unit
    /// thickness.
    pub(crate) fn half_thickness(&self, x: f64) -> f64 {
        self.curves.half_thickness(x)
    }
}

/// Results hold the name in place of the shape.
impl Serialize for Airfoil {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.name)
    }
}

impl Curves {
    fn fitted(kulfan: KulfanParameters) -> Self {
        const STATIONS: u32 = 1000;
        let greatest = |curve: &dyn Fn(f64) -> f64| {
            let heights = (0..=STATIONS).map(|i| curve(f64::from(i) / f64::from(STATIONS)));
            heights.fold(0.0, f64::max)
        };
        Self::Fitted {
            kulfan,
            camber: greatest(&|x| middle_and_half(&kulfan, x)[0]),
            thickness_ratio: 2.0 * greatest(&|x| middle_and_half(&kulfan, x)[1]),
        }
    }

    /// Height of the camber line at a fraction of the chord, for a unit camber.
    fn camber_line(&self, x: f64) -> f64 {
        /// Where the camber line is highest.
        const PEAK: f64 = 0.4;
        match self {
            Self::Generic if x < PEAK => x * (2.0 * PEAK - x) / (PEAK * PEAK),
            Self::Generic => {
                (1.0 - 2.0 * PEAK + x * (2.0 * PEAK - x)) / ((1.0 - PEAK) * (1.0 - PEAK))
            }
            // A symmetric airfoil has no camber to divide by.
            Self::Fitted { camber, .. } if *camber < 1e-9 => 0.0,
            Self::Fitted { kulfan, camber, .. } => middle_and_half(kulfan, x)[0] / camber,
        }
    }

    fn camber_slope(&self, x: f64) -> f64 {
        const STEP: f64 = 1e-6;
        let (front, rear) = ((x - STEP).max(0.0), (x + STEP).min(1.0));
        (self.camber_line(rear) - self.camber_line(front)) / (rear - front)
    }

    fn half_thickness(&self, x: f64) -> f64 {
        match self {
            Self::Generic => {
                let polynomial = x * (-0.1260 + x * (-0.3516 + x * (0.2843 - 0.1015 * x)));
                5.0 * (0.2969 * x.sqrt() + polynomial)
            }
            Self::Fitted {
                kulfan,
                thickness_ratio,
                ..
            } => middle_and_half(kulfan, x)[1] / thickness_ratio,
        }
    }

    fn sides(&self, x: f64, camber: f64, thickness_ratio: f64) -> [f64; 2] {
        let middle = camber * self.camber_line(x);
        let half = thickness_ratio * self.half_thickness(x);
        [middle + half, middle - half]
    }

    /// Outline from the trailing edge over the top to the trailing edge.
    fn outline(&self, camber: f64, thickness_ratio: f64, flap: Flap) -> Vec<Point2> {
        const PANELS: i32 = 80;
        /// Chord fraction over which the outline bends at the hinge.
        const BEND: f64 = 0.06;
        let hinge_height = camber * self.camber_line(FLAP_HINGE);
        (-PANELS..=PANELS)
            .map(|i| {
                let angle = PI * f64::from(i) / f64::from(PANELS);
                let x = 0.5 * (1.0 - angle.cos());
                let [upper, lower] = self.sides(x, camber, thickness_ratio);
                let y = if i <= 0 { upper } else { lower };
                let bent = ((x - FLAP_HINGE) / BEND + 0.5).clamp(0.0, 1.0);
                let turn = match flap {
                    Flap::Up => 0.0,
                    Flap::Down => bent * FLAP_ANGLE.to_radians(),
                };
                let (dx, dy) = (x - FLAP_HINGE, y - hinge_height);
                let (sin, cos) = turn.sin_cos();
                [
                    FLAP_HINGE + dx * cos + dy * sin,
                    hinge_height - dx * sin + dy * cos,
                ]
            })
            .collect()
    }
}

/// Four changes of the camber line and four of half the thickness, as changes of the eight
/// weights of each. They are Bernstein polynomials of degree 4, without the first, which
/// would bend the nose, and of degree 3, written as ones of degree 7.
fn changes_to_weights(changes: &[f64; 8]) -> [[f64; 2]; 8] {
    let choose =
        |n: usize, k: usize| (0..k).fold(1.0, |all, i| all * (n - i) as f64 / (i + 1) as f64);
    let raised = |degree: usize, term: usize, weight: usize| {
        if (term..=term + 7 - degree).contains(&weight) {
            choose(degree, term) * choose(7 - degree, weight - term) / choose(7, weight)
        } else {
            0.0
        }
    };
    std::array::from_fn(|weight| {
        let sum = |degree: usize, first: usize, own: &[f64]| -> f64 {
            let terms = own.iter().zip(first..);
            terms
                .map(|(change, term)| change * raised(degree, term, weight))
                .sum()
        };
        [sum(4, 1, &changes[..4]), sum(3, 0, &changes[4..])]
    })
}

/// Height of the camber line, and half of the thickness, at a fraction of the chord. Kulfan's
/// formula, with the term for the leading edge that AeroSandbox adds.
pub(super) fn middle_and_half(kulfan: &KulfanParameters, x: f64) -> [f64; 2] {
    const BINOMIALS: [f64; 8] = [1.0, 7.0, 21.0, 35.0, 35.0, 21.0, 7.0, 1.0];
    let side = |weights: &[f64; 8]| -> f64 {
        let terms = weights.iter().zip(BINOMIALS).zip(0..);
        let sum: f64 = terms
            .map(|((weight, binomial), k)| weight * binomial * x.powi(k) * (1.0 - x).powi(7 - k))
            .sum();
        sum * x.sqrt() * (1.0 - x)
    };
    let (upper, lower) = (side(&kulfan.upper_weights), side(&kulfan.lower_weights));
    let nose = kulfan.leading_edge_weight * x * (1.0 - x).powf(8.5);
    [
        0.5 * (upper + lower) + nose,
        0.5 * (upper - lower + x * kulfan.te_thickness),
    ]
}

/// An airfoil at one camber, thickness, and flap setting.
#[derive(Debug, Clone, Copy)]
pub struct Section<T> {
    pub(super) camber: T,
    pub(super) thickness_ratio: T,
    pub(super) shape: Shape<T>,
}

/// Weights of the shape functions, in the order of Bora's inputs.
const WEIGHTS: usize = 18;
const UPPER: Range<usize> = 0..8;
const LOWER: Range<usize> = 8..16;

/// An airfoil as Bora takes it. Bora wants unit chord with both ends on the axis, and
/// a deflected flap turns and shortens the line between the ends.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Shape<T> {
    /// Kulfan's shape functions, and the leading and trailing edge terms.
    pub weights: [T; WEIGHTS],
    /// Angle from the undeflected chord line to the line between the ends, in degrees.
    pub turn: T,
    /// One divided by the distance between the ends.
    pub scale: T,
}

/// The shapes of an airfoil with one flap setting, linear in camber and thickness.
///
/// Bora describes a shape by 18 numbers, and fitting them to an outline works on
/// plain numbers only. So the model fits three outlines once, and takes every other camber and
/// thickness on straight lines through them. Camber and thickness then carry gradients, and a
/// shape costs no new fit.
#[derive(Debug, Clone, PartialEq)]
struct Family {
    base: Shape<f64>,
    per_camber: Shape<f64>,
    per_thickness: Shape<f64>,
}

impl Family {
    fn fit(curves: &Curves, flap: Flap) -> Result<Self, AeroError> {
        const CAMBER_STEP: f64 = 0.03;
        const THICKNESS_STEP: f64 = 0.04;
        // One airfoil is exact at its own camber and thickness.
        let (camber, thickness) = match *curves {
            Curves::Generic => (0.0, 0.10),
            Curves::Fitted {
                camber,
                thickness_ratio,
                ..
            } => (camber, thickness_ratio),
        };
        let fit = |camber, thickness| Shape::fit(&curves.outline(camber, thickness, flap));
        let first = fit(camber, thickness)?;
        let per_camber = fit(camber + CAMBER_STEP, thickness)?.slope_from(&first, CAMBER_STEP);
        let per_thickness =
            fit(camber, thickness + THICKNESS_STEP)?.slope_from(&first, THICKNESS_STEP);
        let back = |first: f64, per_camber: f64, per_thickness: f64| {
            first - per_camber * camber - per_thickness * thickness
        };
        Ok(Self {
            base: Shape {
                weights: std::array::from_fn(|i| {
                    back(
                        first.weights[i],
                        per_camber.weights[i],
                        per_thickness.weights[i],
                    )
                }),
                turn: back(first.turn, per_camber.turn, per_thickness.turn),
                scale: back(first.scale, per_camber.scale, per_thickness.scale),
            },
            per_camber,
            per_thickness,
        })
    }

    fn shape<T: Scalar>(&self, camber: T, thickness_ratio: T) -> Shape<T> {
        let blend = |base: f64, per_camber: f64, per_thickness: f64| {
            camber * per_camber + thickness_ratio * per_thickness + base
        };
        let (base, camber, thickness) = (&self.base, &self.per_camber, &self.per_thickness);
        Shape {
            weights: std::array::from_fn(|i| {
                blend(base.weights[i], camber.weights[i], thickness.weights[i])
            }),
            turn: blend(base.turn, camber.turn, thickness.turn),
            scale: blend(base.scale, camber.scale, thickness.scale),
        }
    }
}

impl<T: Scalar> Shape<T> {
    /// The plain weights, sorted the way Bora takes them.
    pub fn kulfan(&self) -> KulfanParameters {
        let weights = self.weights.map(|weight| weight.re());
        let side = |range: Range<usize>| std::array::from_fn(|i| weights[range.start + i]);
        KulfanParameters {
            upper_weights: side(UPPER),
            lower_weights: side(LOWER),
            leading_edge_weight: weights[input_index::LEADING_EDGE_WEIGHT],
            te_thickness: weights[input_index::TE_THICKNESS],
        }
    }
}

impl Shape<f64> {
    fn fit(outline: &[Point2]) -> Result<Self, AeroError> {
        let fitted = FittedAirfoil::from_coordinates(outline).map_err(AeroError::section)?;
        let KulfanParameters {
            upper_weights,
            lower_weights,
            leading_edge_weight,
            te_thickness,
        } = fitted.kulfan;
        let mut weights = [0.0; WEIGHTS];
        weights[UPPER].copy_from_slice(&upper_weights);
        weights[LOWER].copy_from_slice(&lower_weights);
        weights[input_index::LEADING_EDGE_WEIGHT] = leading_edge_weight;
        weights[input_index::TE_THICKNESS] = te_thickness;
        Ok(Self {
            weights,
            turn: fitted.rotation_angle,
            scale: fitted.scale_factor,
        })
    }

    /// Change of shape for each unit of a parameter that differs by `step` from `other`.
    fn slope_from(&self, other: &Self, step: f64) -> Self {
        Self {
            weights: std::array::from_fn(|i| (self.weights[i] - other.weights[i]) / step),
            turn: (self.turn - other.turn) / step,
            scale: (self.scale - other.scale) / step,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// NACA 4412 as a plain outline.
    fn naca_4412() -> Airfoil {
        let outline = Curves::Generic.outline(0.04, 0.12, Flap::Up);
        Airfoil::from_outline("NACA 4412", &outline).unwrap()
    }

    /// The exact area is 0.68508 of thickness times chord, and the theory of thin airfoils gives a
    /// moment of -2.656 for each unit of camber.
    #[test]
    fn area_and_moment_match_closed_formulas() {
        for airfoil in [&*Airfoil::generic(), &naca_4412()] {
            assert!((airfoil.fullness / 0.68508 - 1.0).abs() < 2e-3);
            assert!((airfoil.moment_per_camber / -2.656 - 1.0).abs() < 5e-3);
        }
    }

    #[test]
    fn an_outline_gives_back_the_formulas_that_drew_it() {
        let (generic, read) = (Airfoil::generic(), naca_4412());
        let [camber, thickness] = read.proportions().unwrap();
        assert!((camber - 0.04).abs() < 1e-4 && (thickness - 0.12).abs() < 1e-4);
        for x in [0.02, 0.1, 0.3, 0.5, 0.7, 0.9] {
            let line = camber * read.curves.camber_line(x) - 0.04 * generic.curves.camber_line(x);
            let half = thickness * read.half_thickness(x) - 0.12 * generic.half_thickness(x);
            assert!(line.abs() < 2e-4 && half.abs() < 2e-4, "{x} {line} {half}");
        }
    }
}
