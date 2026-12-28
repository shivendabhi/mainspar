//! Lift and drag of one airfoil section, from Bora.
//!
//! The sections are NACA four-digit airfoils with their greatest camber at 40% of
//! the chord. Camber and thickness are then two smooth numbers.

use bora::{AeroInput, AeroScalarResult, FittedAirfoil, KulfanParameters, ModelSize, NeuralFoil};
use bora::{Point2, input_index};

use crate::Scalar;
use crate::aero::AeroError;

/// Lowest confidence, from 0 to 1, that Bora may report for a result. It drops to
/// zero outside the airfoils and flows that Bora learned from.
const MINIMUM_CONFIDENCE: f64 = 0.7;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Airfoil<T> {
    /// Height of the camber line, divided by chord.
    pub camber: T,
    /// Airfoil thickness divided by chord.
    pub thickness_ratio: T,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flap {
    Up,
    /// A plain flap of 25% chord, 20 degrees down.
    Down,
}

/// Coefficients of a section, and the angle of attack in degrees where they hold.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionFlow<T> {
    pub angle: T,
    pub lift: T,
    pub drag: T,
    /// Change of drag with lift as the angle of attack changes.
    pub drag_per_lift: f64,
}

/// Every airfoil that a wing, tail, or blade can have.
#[derive(Debug, Clone)]
pub struct Sections {
    foil: NeuralFoil,
    clean: Family,
    flapped: Family,
}

impl Sections {
    pub fn new() -> Result<Self, AeroError> {
        let foil = NeuralFoil::new(ModelSize::Large).map_err(AeroError::section)?;
        Ok(Self {
            foil,
            clean: Family::fit(Flap::Up)?,
            flapped: Family::fit(Flap::Down)?,
        })
    }

    /// Coefficients at an angle of attack in degrees.
    pub fn at_angle<T: Scalar>(
        &self,
        airfoil: &Airfoil<T>,
        flap: Flap,
        reynolds: T,
        angle: T,
    ) -> Result<SectionFlow<T>, AeroError> {
        self.flow_at(&self.family(flap).shape(airfoil), reynolds, angle)
    }

    /// Coefficients where the section makes a given lift.
    pub fn at_lift<T: Scalar>(
        &self,
        airfoil: &Airfoil<T>,
        flap: Flap,
        reynolds: T,
        lift: T,
    ) -> Result<SectionFlow<T>, AeroError> {
        const STEPS: usize = 30;
        const LARGEST_STEP: f64 = 3.0;
        let shape = self.family(flap).shape(airfoil);
        // Lift grows by about 0.1 for each degree.
        let zero_lift = -airfoil.camber.re() * 100.0;
        let mut angle = lift.re() * 10.0 + zero_lift;
        for _ in 0..STEPS {
            let result = self.run_bora(&shape, reynolds.re(), angle);
            let slope = result.gradient.cl[input_index::ALPHA] / shape.scale.re();
            let excess = result.output.cl / shape.scale.re() - lift.re();
            if excess.abs() < 1e-9 {
                // One more step, with gradients, gives the angle its gradient.
                let there = self.with_gradients(&shape, &result, reynolds, T::from(angle))?;
                let angle = T::from(angle) - (there.lift - lift) / slope;
                return self.with_gradients(&shape, &result, reynolds, angle);
            }
            if slope <= 0.0 {
                break;
            }
            angle -= (excess / slope).clamp(-LARGEST_STEP, LARGEST_STEP);
        }
        Err(AeroError::LiftOutOfReach { lift: lift.re() })
    }

    /// The greatest lift coefficient, corrected to wind tunnel tests.
    pub fn max_lift<T: Scalar>(
        &self,
        airfoil: &Airfoil<T>,
        flap: Flap,
        reynolds: T,
    ) -> Result<T, AeroError> {
        const LOWEST_ANGLE: f64 = 4.0;
        const STEP: f64 = 2.0;
        const STEPS: usize = 10;
        let shape = self.family(flap).shape(airfoil);
        let slope = |angle: f64| {
            self.run_bora(&shape, reynolds.re(), angle).gradient.cl[input_index::ALPHA]
        };
        // The lift curve can have two peaks, so look at all of them.
        let mut peaks = Vec::new();
        let mut low = (LOWEST_ANGLE, slope(LOWEST_ANGLE));
        for step in 1..=STEPS {
            let angle = LOWEST_ANGLE + STEP * step as f64;
            let high = (angle, slope(angle));
            if low.1 > 0.0 && high.1 <= 0.0 {
                peaks.push(zero_between(slope, low, high));
            }
            low = high;
        }
        // Past the stall Bora can show a false peak, which it reports with no confidence.
        let peak = peaks
            .into_iter()
            .map(|angle| (angle, self.run_bora(&shape, reynolds.re(), angle).output))
            .max_by(|(_, a), (_, b)| {
                let known = |confidence: f64| confidence >= MINIMUM_CONFIDENCE;
                known(a.analysis_confidence)
                    .cmp(&known(b.analysis_confidence))
                    .then(a.cl.total_cmp(&b.cl))
            });
        let (angle, _) = peak.ok_or(AeroError::NoStall)?;
        // Lift does not change with angle here, so the angle needs no gradient.
        let peak = self.flow_at(&shape, reynolds, T::from(angle))?;
        Ok(peak.lift * measured_share(airfoil, reynolds))
    }

    fn family(&self, flap: Flap) -> &Family {
        match flap {
            Flap::Up => &self.clean,
            Flap::Down => &self.flapped,
        }
    }

    fn flow_at<T: Scalar>(
        &self,
        shape: &Shape<T>,
        reynolds: T,
        angle: T,
    ) -> Result<SectionFlow<T>, AeroError> {
        let result = self.run_bora(shape, reynolds.re(), angle.re());
        self.with_gradients(shape, &result, reynolds, angle)
    }

    /// Bora on the real parts, with the angle of attack in degrees.
    fn run_bora<T: Scalar>(&self, shape: &Shape<T>, reynolds: f64, angle: f64) -> AeroScalarResult {
        let weights = shape.weights.map(|weight| weight.re());
        let mut kulfan = KulfanParameters {
            leading_edge_weight: weights[input_index::LEADING_EDGE_WEIGHT],
            te_thickness: weights[input_index::TE_THICKNESS],
            ..KulfanParameters::default()
        };
        let (upper, lower) = weights[..16].split_at(8);
        kulfan.upper_weights.copy_from_slice(upper);
        kulfan.lower_weights.copy_from_slice(lower);
        self.foil.analyze_scalars_with_gradients(&AeroInput {
            kulfan,
            alpha: angle + shape.turn.re(),
            re: reynolds,
            ..AeroInput::default()
        })
    }

    /// Joins Bora's gradients to the gradients of the shape and the flow, and refuses
    /// a result that Bora has too little confidence in.
    fn with_gradients<T: Scalar>(
        &self,
        shape: &Shape<T>,
        result: &AeroScalarResult,
        reynolds: T,
        angle: T,
    ) -> Result<SectionFlow<T>, AeroError> {
        let confidence = result.output.analysis_confidence;
        if confidence.is_nan() || confidence < MINIMUM_CONFIDENCE {
            return Err(AeroError::SectionOutOfRange {
                confidence,
                angle: angle.re(),
                reynolds: reynolds.re(),
            });
        }
        let changes = |x: T| x - x.re();
        let join = |value: f64, gradient: &[f64]| {
            let mut joined = changes(angle + shape.turn) * gradient[input_index::ALPHA]
                + changes(reynolds) * gradient[input_index::RE]
                + value;
            for (weight, slope) in shape.weights.iter().zip(gradient) {
                joined += changes(*weight) * *slope;
            }
            joined / shape.scale
        };
        Ok(SectionFlow {
            angle,
            lift: join(result.output.cl, &result.gradient.cl),
            drag: join(result.output.cd, &result.gradient.cd),
            drag_per_lift: result.gradient.cd[input_index::ALPHA]
                / result.gradient.cl[input_index::ALPHA],
        })
    }
}

/// Greatest lift in wind tunnel tests, divided by the greatest lift from Bora.
///
/// The constants are a least squares fit to the 56 tests of plain airfoils in
/// `tests/section_max_lift.rs`, from 8 to 24% thick and at Reynolds numbers from
/// 40 thousand to 9 million. Use it from 2% camber up. Use with a flap is an assumption.
fn measured_share<T: Scalar>(airfoil: &Airfoil<T>, reynolds: T) -> T {
    let thickness = airfoil.thickness_ratio / 0.12 - 1.0;
    let camber = airfoil.camber / 0.04;
    let scale = (reynolds / 1e6).log10();
    (thickness * -0.0723 - thickness * thickness * 0.2121 - scale * 0.0803 - camber * 0.0506
        + thickness * scale * 0.2192
        - 0.0957)
        .exp()
}

/// Regula falsi between a positive and a negative point `(x, f(x))`. It halves the
/// weight of an end that stays put.
fn zero_between(f: impl Fn(f64) -> f64, mut low: (f64, f64), mut high: (f64, f64)) -> f64 {
    const STEPS: usize = 40;
    let mut x = high.0;
    for _ in 0..STEPS {
        let previous = x;
        x = (low.0 * high.1 - high.0 * low.1) / (high.1 - low.1);
        if (x - previous).abs() < 1e-7 {
            break;
        }
        let here = f(x);
        if here > 0.0 {
            low = (x, here);
            high.1 *= 0.5;
        } else {
            high = (x, here);
            low.1 *= 0.5;
        }
    }
    x
}

// The shapes that Bora reads.

/// Hinge of the plain flap, as a fraction of the chord.
pub(super) const FLAP_HINGE: f64 = 0.75;
/// Bora loses confidence at larger angles.
const FLAP_ANGLE: f64 = 20.0;
/// Weights of the shape functions, in the order of Bora's inputs.
const WEIGHTS: usize = 18;

/// An airfoil as Bora takes it. Bora wants unit chord with both ends on the axis, and
/// a deflected flap turns and shortens the line between the ends.
#[derive(Debug, Clone, Copy)]
struct Shape<T> {
    /// Kulfan's shape functions, and the leading and trailing edge terms.
    weights: [T; WEIGHTS],
    /// Angle from the undeflected chord line to the line between the ends, in degrees.
    turn: T,
    /// One divided by the distance between the ends.
    scale: T,
}

/// The shapes of all airfoils with one flap setting, linear in camber and thickness.
///
/// Bora describes a shape by 18 numbers, and fitting them to an outline works on
/// plain numbers only. So the model fits three outlines once, one thin, one thick,
/// and one cambered, and takes every other airfoil on straight lines through them.
/// Camber and thickness then carry gradients, and a shape costs no new fit.
#[derive(Debug, Clone)]
struct Family {
    base: Shape<f64>,
    per_camber: Shape<f64>,
    per_thickness: Shape<f64>,
}

impl Family {
    fn fit(flap: Flap) -> Result<Self, AeroError> {
        const CAMBER: f64 = 0.03;
        const THICKNESS: [f64; 2] = [0.10, 0.14];
        let thin = Shape::fit(0.0, THICKNESS[0], flap)?;
        let thick = Shape::fit(0.0, THICKNESS[1], flap)?;
        let cambered = Shape::fit(CAMBER, THICKNESS[0], flap)?;
        let per_thickness = thick.slope_from(&thin, THICKNESS[1] - THICKNESS[0]);
        let per_camber = cambered.slope_from(&thin, CAMBER);
        let base = Shape {
            weights: std::array::from_fn(|i| {
                thin.weights[i] - per_thickness.weights[i] * THICKNESS[0]
            }),
            turn: thin.turn - per_thickness.turn * THICKNESS[0],
            scale: thin.scale - per_thickness.scale * THICKNESS[0],
        };
        Ok(Self {
            base,
            per_camber,
            per_thickness,
        })
    }

    fn shape<T: Scalar>(&self, airfoil: &Airfoil<T>) -> Shape<T> {
        let blend = |base: f64, per_camber: f64, per_thickness: f64| {
            airfoil.camber * per_camber + airfoil.thickness_ratio * per_thickness + base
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

impl Shape<f64> {
    fn fit(camber: f64, thickness_ratio: f64, flap: Flap) -> Result<Self, AeroError> {
        let points = outline(camber, thickness_ratio, flap);
        let fitted = FittedAirfoil::from_coordinates(&points).map_err(AeroError::section)?;
        let KulfanParameters {
            upper_weights,
            lower_weights,
            leading_edge_weight,
            te_thickness,
        } = fitted.kulfan;
        let mut weights = [0.0; WEIGHTS];
        weights[..8].copy_from_slice(&upper_weights);
        weights[8..16].copy_from_slice(&lower_weights);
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

/// Where the camber line is highest, as a fraction of the chord.
const CAMBER_PEAK: f64 = 0.4;

/// Height of the camber line at a fraction of the chord, for a unit camber.
fn camber_line(x: f64) -> f64 {
    let peak = CAMBER_PEAK;
    if x < peak {
        x * (2.0 * peak - x) / (peak * peak)
    } else {
        (1.0 - 2.0 * peak + x * (2.0 * peak - x)) / ((1.0 - peak) * (1.0 - peak))
    }
}

/// Moment coefficient of an airfoil about its quarter chord for each unit of camber, nose up.
/// From the theory of thin airfoils, for this camber line.
pub(crate) const MOMENT_PER_CAMBER: f64 = -2.656;

/// Slope of the camber line at a fraction of the chord, for a unit camber.
pub(super) fn camber_slope(x: f64) -> f64 {
    let part = if x < CAMBER_PEAK {
        CAMBER_PEAK
    } else {
        1.0 - CAMBER_PEAK
    };
    2.0 * (CAMBER_PEAK - x) / (part * part)
}

/// Distance from the camber line to the surface at a fraction of the chord, for a unit
/// thickness.
pub(crate) fn half_thickness(x: f64) -> f64 {
    5.0 * (0.2969 * x.sqrt() + x * (-0.1260 + x * (-0.3516 + x * (0.2843 - 0.1015 * x))))
}

/// Airfoil outline from the trailing edge over the top to the trailing edge.
fn outline(camber: f64, thickness_ratio: f64, flap: Flap) -> Vec<Point2> {
    const PANELS: i32 = 80;
    /// Chord fraction over which the outline bends at the hinge.
    const BEND: f64 = 0.06;
    let hinge_height = camber * camber_line(FLAP_HINGE);
    (-PANELS..=PANELS)
        .map(|i| {
            let angle = std::f64::consts::PI * f64::from(i) / f64::from(PANELS);
            let x = 0.5 * (1.0 - angle.cos());
            let side = if i <= 0 { 1.0 } else { -1.0 };
            let y = camber * camber_line(x) + side * thickness_ratio * half_thickness(x);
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
