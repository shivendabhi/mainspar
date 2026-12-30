//! The surfaces of an aircraft that have parts, as sizing left them.

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use super::PartsError;
use super::loft::Frame;
use crate::aero::Airfoil;
use crate::design::Surface;
use crate::sizing::{Aircraft, Brief, SizingError};
use crate::structure::{
    Construction, SparSection, SurfaceConstruction, TailStyle, WingStyle, tail_spar,
};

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

    /// The horizontal tail and the fin, or the V tail. They have the generic airfoil, no camber,
    /// and the stock skin, as in the mass list.
    pub fn tail(brief: &Brief, aircraft: &Aircraft) -> Result<Vec<Self>, PartsError> {
        let construction = construction(brief)?;
        let (wing, tail) = (&aircraft.design.wing, &aircraft.design.tail);
        let loads = brief.rules.loads(&brief.mission, aircraft.flown.airspeed);
        let pressure = loads
            .limit_loads(&wing.surface, aircraft.flown.takeoff_mass)
            .tail_pressure;
        let own = |name, surface: Surface<f64>, halves| Self {
            name,
            surface,
            airfoil: Airfoil::generic(),
            camber: 0.0,
            washout: 0.0,
            droop: 0.0,
            x: wing.x + tail.arm,
            skin: construction.tail.stock_skin(),
            spar: tail_spar(&surface, &construction.tail, pressure, loads.safety_factor),
            construction: construction.tail.clone(),
            cap_shape: match brief.style.tail {
                TailStyle::Film => 1.0,
                TailStyle::Shell => 12.5,
            },
            as_built: construction.allowances.as_built,
            halves,
        };
        let half_thickness = 0.5 * tail.surface.thickness_ratio * tail.surface.root_chord;
        // The upper sides of a V tail meet in the middle, with a gap below them.
        let out = half_thickness * tail.dihedral.tan();
        let raised =
            [1.0, -1.0].map(|side| Frame::rolled(tail.height, side * tail.dihedral, side * out));
        let Some(fin) = tail.fin else {
            return Ok(vec![own("tail", tail.surface, halves(raised))]);
        };
        // A fin is one half of a surface that has twice its span. It stands on the horizontal tail.
        let doubled = Surface {
            span: 2.0 * fin.span,
            ..fin
        };
        let upright = Half {
            name: "fin",
            mirrored: false,
            frame: Frame::rolled(tail.height + half_thickness, FRAC_PI_2, 0.0),
        };
        Ok(vec![
            own("horizontal tail", tail.surface, halves(raised)),
            own("vertical tail", doubled, vec![upright]),
        ])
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
