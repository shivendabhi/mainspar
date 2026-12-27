//! Works out from weighed parts how far builders differ from the model.

use mainspar::material::{Estimate, Properties};

use crate::prediction::{Part, weigh};
use crate::record::{airframes, measured_parts};

pub struct Fit {
    pub property: &'static str,
    pub estimate: Estimate,
    /// Aircraft, and its weighed part divided by the calculated one.
    pub samples: Vec<(String, f64)>,
}

/// Two-sided 90% points of Student's t distribution, for the degrees of freedom of
/// the two fits.
const STUDENT_T: [(usize, f64); 2] = [(12, 1.782), (63, 1.669)];

fn student_t(freedom: usize) -> f64 {
    STUDENT_T
        .into_iter()
        .find_map(|(known, value)| (known == freedom).then_some(value))
        .unwrap_or_else(|| panic!("add the t value for {freedom} degrees of freedom"))
}

pub fn fits() -> Vec<Fit> {
    vec![as_built(), landing_gear()]
}

/// The best estimate stays at the sum of the parts, so the spread is measured from
/// there.
fn as_built() -> Fit {
    let samples: Vec<_> = [Part::Wing, Part::Tail, Part::Body]
        .into_iter()
        .flat_map(samples)
        .collect();
    let squares: f64 = samples.iter().map(|(_, ratio)| ratio.ln().powi(2)).sum();
    let reach = student_t(samples.len()) * (squares / samples.len() as f64).sqrt();
    fit("allowance.as_built", 0.0, reach, samples)
}

/// The landing gear has no parts, so its share of the takeoff mass is the geometric
/// mean of the weighed ones.
fn landing_gear() -> Fit {
    let property = "allowance.landing_gear";
    let current = Properties::standard().get(property).unwrap();
    let samples = samples(Part::LandingGear);
    let count = samples.len() as f64;
    let mean = samples.iter().map(|(_, ratio)| ratio.ln()).sum::<f64>() / count;
    let squares: f64 = samples
        .iter()
        .map(|(_, ratio)| (ratio.ln() - mean).powi(2))
        .sum();
    // The next aircraft differs from the mean, and the mean is uncertain too.
    let scatter = (squares / (count - 1.0) * (1.0 + 1.0 / count)).sqrt();
    let reach = student_t(samples.len() - 1) * scatter;
    fit(property, mean + current.ln(), reach, samples)
}

/// `middle` and `reach` are logarithms.
fn fit(property: &'static str, middle: f64, reach: f64, samples: Vec<(String, f64)>) -> Fit {
    Fit {
        property,
        estimate: Estimate {
            value: middle.exp(),
            low: (middle - reach).exp(),
            high: (middle + reach).exp(),
        },
        samples,
    }
}

fn samples(part: Part) -> Vec<(String, f64)> {
    airframes()
        .into_iter()
        .filter_map(|(name, airframe)| {
            let parts = measured_parts(&name);
            let measured = match part {
                Part::Wing => parts.wing,
                Part::Tail => parts.tail,
                Part::Body => parts.body.filter(|_| airframe.style.body.is_some()),
                Part::LandingGear => parts.landing_gear.filter(|_| airframe.style.landing_gear),
                Part::Boom | Part::Equipment => None,
            }?;
            let list = weigh(&airframe, &Properties::standard()).unwrap();
            Some((name, measured / part.mass(&list)))
        })
        .collect()
}
