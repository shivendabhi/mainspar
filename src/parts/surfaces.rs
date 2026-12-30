//! The surfaces of an aircraft that have parts, as sizing left them.

use std::sync::Arc;

use super::PartsError;
use super::loft::Frame;
use crate::aero::Airfoil;
use crate::design::Surface;
use crate::sizing::{Aircraft, Brief, SizingError};
use crate::structure::{Construction, SparSection, SurfaceConstruction, WingStyle};

/// One lifting surface to lay out, in its own coordinates: x aft, y from the root to the tip,
/// and z up.
pub(super) struct LiftingSurface {
    /// In the mass list.
    pub name: &'static str,
    /// From tip to tip, also where only one half is built.
    pub surface: Surface<f64>,
    pub airfoil: Arc<Airfoil>,
    pub camber: f64,
    /// Angle by which the tips point down from the root as built.
    pub washout: f64,
    /// How far the tips are built below the root.
    pub droop: f64,
    /// Of the quarter chord.
    pub x: f64,
    /// Thickness of the sized skin, all layers together.
    pub skin: f64,
    /// What the spar must carry, from the root to the tip.
    pub spar: Vec<SparSection<f64>>,
    pub construction: SurfaceConstruction,
    /// Width of a cap divided by its height, where there is room for it.
    pub cap_shape: f64,
    /// Finished mass divided by planned mass.
    pub as_built: f64,
    pub halves: Vec<Half>,
}

/// One half of a surface, and where it sits.
pub(super) struct Half {
    /// In the names of its parts.
    pub name: &'static str,
    /// Built towards -y.
    pub mirrored: bool,
    pub frame: Frame,
}

impl LiftingSurface {
    pub fn wing(brief: &Brief, aircraft: &Aircraft) -> Result<Self, PartsError> {
        let construction = construction(brief)?;
        let (wing, flex) = (&aircraft.design.wing, &aircraft.wing_flex);
        Ok(Self {
            name: "wing",
            surface: wing.surface,
            airfoil: wing.airfoil.clone(),
            camber: wing.camber,
            washout: flex.build_washout,
            droop: flex.tip_rise,
            x: wing.x,
            skin: wing.skin,
            spar: flex.spar.clone(),
            construction: construction.wing,
            // As the smallest caps, a square stick or a strip of 5 mm by 0.4 mm.
            cap_shape: match brief.style.wing {
                WingStyle::WoodRibs => 1.0,
                WingStyle::CarbonSparRibs | WingStyle::Shell => 12.5,
            },
            as_built: construction.allowances.as_built,
            halves: halves([Frame::LEVEL; 2]),
        })
    }
}

fn construction(brief: &Brief) -> Result<Construction, PartsError> {
    let construction = brief.style.construction(&brief.properties);
    Ok(construction.map_err(SizingError::from)?)
}

/// The right and the left half.
fn halves([right, left]: [Frame; 2]) -> Vec<Half> {
    [("right", false, right), ("left", true, left)]
        .map(|(name, mirrored, frame)| Half {
            name,
            mirrored,
            frame,
        })
        .into()
}
