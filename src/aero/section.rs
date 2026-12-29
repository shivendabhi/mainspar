//! Lift and drag of one airfoil section, from Bora.

use bora::{AeroInput, AeroScalarResult, KulfanParameters, ModelSize, NeuralFoil, input_index};

use crate::Scalar;
use crate::aero::AeroError;
use crate::aero::airfoil::{Section, Shape};

/// Changes to the results of every airfoil, to see what they do to an aircraft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Trial {
    /// Factors on the results, and on the Reynolds number that they are read at.
    pub drag: f64,
    pub max_lift: f64,
    pub reynolds: f64,
    /// Place along the chord behind which the flow is turbulent on both sides.
    pub turbulent_from: f64,
    /// Whether drag is the mean at 10% less and 10% more lift, each at the Reynolds number and
    /// at 70% of it. A shape that is good at one point only then gains nothing.
    pub averaged: bool,
    /// Lowest confidence, from 0 to 1, that Bora may report for a result. It drops to
    /// zero outside the airfoils and flows that Bora learned from.
    pub lowest_confidence: f64,
}

impl Default for Trial {
    fn default() -> Self {
        Self {
            drag: 1.0,
            max_lift: 1.0,
            reynolds: 1.0,
            turbulent_from: 1.0,
            averaged: false,
            lowest_confidence: 0.7,
        }
    }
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

/// The network that gives the lift and drag of every [`Section`].
#[derive(Debug, Clone)]
pub struct Sections {
    foil: NeuralFoil,
    trial: Trial,
}

impl Sections {
    pub fn new() -> Result<Self, AeroError> {
        let foil = NeuralFoil::new(ModelSize::Large).map_err(AeroError::section)?;
        Ok(Self {
            foil,
            trial: Trial::default(),
        })
    }

    pub(crate) fn trial(&self) -> Trial {
        self.trial
    }

    pub(super) fn on_trial(&self, trial: Trial) -> Self {
        Self {
            foil: self.foil.clone(),
            trial,
        }
    }

    /// Coefficients at an angle of attack in degrees.
    pub fn at_angle<T: Scalar>(
        &self,
        section: &Section<T>,
        reynolds: T,
        angle: T,
    ) -> Result<SectionFlow<T>, AeroError> {
        self.flow_at(&section.shape, reynolds * self.trial.reynolds, angle)
    }

    /// Coefficients where the section makes a given lift.
    pub fn at_lift<T: Scalar>(
        &self,
        section: &Section<T>,
        reynolds: T,
        lift: T,
    ) -> Result<SectionFlow<T>, AeroError> {
        let mut flow = self.at_one_lift(section, reynolds, lift)?;
        if self.trial.averaged {
            (flow.drag, flow.drag_per_lift) = (T::from(0.0), 0.0);
            for (share, change) in [(1.0, 0.9), (1.0, 1.1), (0.7, 0.9), (0.7, 1.1)] {
                let near = self.at_one_lift(section, reynolds * share, lift * change)?;
                flow.drag += near.drag * 0.25;
                flow.drag_per_lift += near.drag_per_lift * change * 0.25;
            }
        }
        Ok(flow)
    }

    fn at_one_lift<T: Scalar>(
        &self,
        section: &Section<T>,
        reynolds: T,
        lift: T,
    ) -> Result<SectionFlow<T>, AeroError> {
        const STEPS: usize = 30;
        const LARGEST_STEP: f64 = 3.0;
        let (shape, reynolds) = (&section.shape, reynolds * self.trial.reynolds);
        // Lift grows by about 0.1 for each degree.
        let zero_lift = -section.camber.re() * 100.0;
        let mut angle = lift.re() * 10.0 + zero_lift;
        for _ in 0..STEPS {
            let result = self.run_bora(shape, reynolds.re(), angle);
            let slope = result.gradient.cl[input_index::ALPHA] / shape.scale.re();
            let excess = result.output.cl / shape.scale.re() - lift.re();
            if excess.abs() < 1e-9 {
                // One more step, with gradients, gives the angle its gradient.
                let there = self.with_gradients(shape, &result, reynolds, T::from(angle))?;
                let angle = T::from(angle) - (there.lift - lift) / slope;
                return self.with_gradients(shape, &result, reynolds, angle);
            }
            if slope <= 0.0 {
                break;
            }
            angle -= (excess / slope).clamp(-LARGEST_STEP, LARGEST_STEP);
        }
        Err(AeroError::LiftOutOfReach { lift: lift.re() })
    }

    /// The greatest lift coefficient, corrected to wind tunnel tests.
    pub fn max_lift<T: Scalar>(&self, section: &Section<T>, reynolds: T) -> Result<T, AeroError> {
        const LOWEST_ANGLE: f64 = 4.0;
        const STEP: f64 = 2.0;
        const STEPS: usize = 10;
        let (shape, reynolds) = (&section.shape, reynolds * self.trial.reynolds);
        let slope =
            |angle: f64| self.run_bora(shape, reynolds.re(), angle).gradient.cl[input_index::ALPHA];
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
            .map(|angle| (angle, self.run_bora(shape, reynolds.re(), angle).output))
            .max_by(|(_, a), (_, b)| {
                let known = |confidence: f64| confidence >= self.trial.lowest_confidence;
                known(a.analysis_confidence)
                    .cmp(&known(b.analysis_confidence))
                    .then(a.cl.total_cmp(&b.cl))
            });
        let (angle, _) = peak.ok_or(AeroError::NoStall)?;
        // Lift does not change with angle here, so the angle needs no gradient.
        let peak = self.flow_at(shape, reynolds, T::from(angle))?;
        Ok(peak.lift * measured_share(section, reynolds) * self.trial.max_lift)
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
            xtr_upper: self.trial.turbulent_from,
            xtr_lower: self.trial.turbulent_from,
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
        if confidence.is_nan() || confidence < self.trial.lowest_confidence {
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
            drag: join(result.output.cd, &result.gradient.cd) * self.trial.drag,
            drag_per_lift: self.trial.drag * result.gradient.cd[input_index::ALPHA]
                / result.gradient.cl[input_index::ALPHA],
        })
    }
}

/// Greatest lift in wind tunnel tests, divided by the greatest lift from Bora.
///
/// The constants are a least squares fit to the 56 tests of plain airfoils in
/// `tests/section_max_lift.rs`, from 8 to 24% thick and at Reynolds numbers from
/// 40 thousand to 9 million. Use it from 2% camber up. Use with a flap is an assumption.
fn measured_share<T: Scalar>(section: &Section<T>, reynolds: T) -> T {
    let thickness = section.thickness_ratio / 0.12 - 1.0;
    let camber = section.camber / 0.04;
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
