//! The lifting surfaces of a finished aircraft as parts that you can build.
//!
//! Sizing works with a mass for each kind of part. [`SurfaceParts`] turns a wing or a tail into
//! whole parts with a shape, from the same numbers. Every solid gives its own mass.

mod body;
mod layout;
#[cfg_attr(not(test), expect(dead_code))]
mod loft;
mod profile;
mod step;
mod surfaces;

use std::collections::BTreeMap;

use serde::Serialize;
use thiserror::Error;

pub use body::BodyParts;

use crate::corrections::{BetterNumber, Quantity, refine};
use crate::design::Concept;
use crate::mass::SourceId;
use crate::sizing::{Aircraft, Brief, Models, Outcome, SizingError, Unknowns, evaluate};
use layout::Layout;
use loft::{Frame, Loft};
use surfaces::LiftingSurface;

#[derive(Debug, Clone, PartialEq, Error)]
pub enum PartsError {
    #[error(transparent)]
    Sizing(#[from] SizingError),
    /// The distance is from the root of a surface, or from the nose.
    #[error("the {part} of the {component} does not fit {distance:.3} m along it")]
    DoesNotFit {
        component: &'static str,
        part: &'static str,
        distance: f64,
    },
    #[error("the {first} and the {second} would share space {distance:.3} m behind the nose")]
    Overlap {
        first: String,
        second: String,
        distance: f64,
    },
    #[error("the parts bring their own masses, but the brief has a better mass for `{0}`")]
    MassGiven(String),
    #[error("no aircraft with parts from stock flies the mission")]
    NoAircraft,
}

/// An aircraft with the masses of real wing parts and a skin from stock.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Built {
    /// Meets every requirement. Its takeoff mass counts the parts, to within 0.1%.
    pub aircraft: Aircraft,
    pub wing: SurfaceParts,
}

/// Sizes an aircraft again with a wing that you can build.
///
/// The skin takes the thickness from stock on either side of that of `ideal`, and sizing finds
/// the best aircraft with each. A `wing_skin` that the brief fixes stays. The masses of the parts
/// are better numbers for the mass list, so the brief cannot have its own for the same parts.
pub fn build(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    ideal: &Aircraft,
) -> Result<Built, PartsError> {
    for (line, _) in SurfaceParts::wing(brief, ideal)?.masses() {
        if let Some(name) = brief.corrections.better_mass_for(line) {
            return Err(PartsError::MassGiven(name.to_owned()));
        }
    }
    let skins = match brief.fixed.wing_skin {
        Some(fixed) => vec![fixed],
        None => {
            let step = brief.style.wing.skin_step();
            let (thinnest, thickest) = brief.style.wing.skin_range();
            let steps = ideal.unknowns.wing_skin / step;
            let mut skins = [(steps + ROUNDING).floor(), (steps - ROUNDING).ceil()]
                .map(|steps| (steps * step).clamp(thinnest, thickest))
                .to_vec();
            skins.dedup();
            skins
        }
    };
    // The parts of one skin may fit where those of the other do not.
    let (mut found, mut failed) = (Vec::new(), PartsError::NoAircraft);
    for skin in skins {
        match build_with_skin(brief, concept, models, skin) {
            Ok(built) => found.push(built),
            Err(PartsError::Sizing(error)) => return Err(error.into()),
            Err(error) => failed = error,
        }
    }
    let burden = |built: &Built| built.aircraft.burden();
    let best = found
        .into_iter()
        .min_by(|a, b| burden(a).total_cmp(&burden(b)));
    best.ok_or(failed)
}

fn build_with_skin(
    brief: &Brief,
    concept: Concept,
    models: &Models,
    skin: f64,
) -> Result<Built, PartsError> {
    const ROUNDS: usize = 6;
    let mut brief = brief.clone();
    brief.fixed.wing_skin = Some(skin);
    let masses = |design: &Unknowns<f64>| {
        let aircraft = evaluate(&brief, concept, models, design)?;
        let wing = SurfaceParts::wing(&brief, &aircraft)?;
        let better = wing.masses().into_iter().map(|(line, value)| BetterNumber {
            quantity: Quantity::Mass(line.to_owned()),
            value,
            source: SourceId("wing parts".to_owned()),
        });
        Ok::<_, PartsError>(better.collect())
    };
    let mut found = refine(&brief, concept, models, 1, ROUNDS, &[], masses)?;
    let Some(Outcome::Solved(aircraft)) = found.rounds.pop() else {
        return Err(PartsError::NoAircraft);
    };
    let wing = SurfaceParts::wing(&found.brief, &aircraft)?;
    Ok(Built {
        aircraft: *aircraft,
        wing,
    })
}

/// Share of a layer that counts as none.
const ROUNDING: f64 = 1e-6;

/// One lifting surface as parts. Coordinates are in metres from the nose, x aft, y to the right,
/// and z up, with the chord at the wing root level.
///
/// The wing has the shape to build, with [`build_washout`](crate::structure::WingFlex) and with
/// its tips lower by `tip_rise`. The tail is flat. The covering, the edges, the diagonals, the
/// hinges, and the joints have no shape here.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SurfaceParts {
    /// In the mass list.
    #[serde(skip)]
    name: &'static str,
    /// Each solid of the surface.
    pub parts: Vec<Part>,
    /// Caps at the root, at the tip, and at three places between them. Their edges are straight
    /// from one place to the next.
    pub caps: Vec<CapSize>,
    /// Of the web between each two places, laminate and core together.
    pub web_thicknesses: [f64; STRETCHES],
    pub ribs: usize,
    /// Distance from the middle of one rib to the middle of the next.
    pub rib_spacing: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Part {
    pub name: String,
    /// Line of the mass list that the part belongs to.
    pub line: String,
    pub mass: f64,
    pub volume: f64,
    pub centre: [f64; 3],
    #[serde(skip)]
    solid: Loft,
    #[serde(skip)]
    frame: Frame,
}

impl Part {
    fn new(name: String, line: String, density: f64, solid: Loft, frame: Frame) -> Self {
        let (volume, centre) = solid.volume();
        Self {
            name,
            line,
            mass: volume * density,
            volume,
            centre: frame.point(centre),
            solid,
            frame,
        }
    }
}

/// Mass of each line of the mass list that the parts have.
fn masses(parts: &[Part]) -> BTreeMap<&str, f64> {
    let mut masses = BTreeMap::new();
    for part in parts {
        *masses.entry(&*part.line).or_insert(0.0) += part.mass;
    }
    masses
}

/// The text of a STEP file with every part.
fn step_of<'a>(product: &str, parts: impl Iterator<Item = &'a Part>) -> String {
    let solids = parts.map(|part| (part.name.as_str(), &part.solid, &part.frame));
    step::write(product, solids)
}

/// One spar cap at a distance from the root.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct CapSize {
    pub distance: f64,
    pub width: f64,
    pub height: f64,
}

/// Each half of a surface has this many stretches with straight edges.
const STRETCHES: usize = 4;

impl SurfaceParts {
    /// The parts of the wing of an aircraft that was sized for `brief`.
    pub fn wing(brief: &Brief, aircraft: &Aircraft) -> Result<Self, PartsError> {
        Layout::new(brief, LiftingSurface::wing(brief, aircraft)?)?.parts()
    }

    /// The parts of the horizontal tail and then of the fin, or of the V tail.
    pub fn tail(brief: &Brief, aircraft: &Aircraft) -> Result<Vec<Self>, PartsError> {
        let surfaces = LiftingSurface::tail(brief, aircraft)?.into_iter();
        surfaces
            .map(|surface| Layout::new(brief, surface)?.parts())
            .collect()
    }

    /// Mass of each line of the mass list that has parts here.
    pub fn masses(&self) -> BTreeMap<&str, f64> {
        masses(&self.parts)
    }

    /// The text of a STEP file with every solid.
    pub fn step(&self) -> String {
        step_of(self.name, self.parts.iter())
    }
}

#[cfg(test)]
mod tests;
