//! The body, the boom, the landing gear, and the equipment of a finished aircraft as parts.

mod boom;
mod equipment;
mod gear;
mod hull;
mod shell;
#[cfg(test)]
mod tests;
mod truss;

use std::collections::BTreeMap;

use serde::Serialize;

use super::loft::{Edge, Frame, Loft, Section};
use super::{Part, PartsError, SurfaceParts, masses, step_of};
use crate::sizing::{Aircraft, Brief, Models, SizingError};
use crate::structure::{BodySizes, Construction, sized_body};
use boom::Axis;
use hull::{Hull, Walls};

/// The body of an aircraft as parts, with its boom and landing gear. Coordinates are in metres from the nose,
/// x aft, y to the right, and z up, with the chord at the wing root level. The wing sits on the
/// body, and the tail on the boom.
///
/// The covering, the glue, the joints, the motor pods, the propellers, and the speed controllers
/// have no shape here.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BodyParts {
    /// Each solid of the airframe.
    pub parts: Vec<Part>,
    /// The battery, the payload, the avionics, and the motors as plain boxes and cylinders, at
    /// the masses of the mass list. They are not airframe.
    pub equipment: Vec<Part>,
}

/// A solid, and where it lies.
type Shape = (Loft, Frame);

/// What the parts of a body are made from.
struct Fuselage<'a> {
    brief: &'a Brief,
    aircraft: &'a Aircraft,
    construction: Construction,
    hull: Hull,
    /// What the loads ask of the body.
    sizes: BodySizes<f64>,
    boom: Option<Axis>,
}

impl BodyParts {
    /// The parts of an aircraft that was sized for `brief`, under its `wing`.
    pub fn new(
        brief: &Brief,
        models: &Models,
        aircraft: &Aircraft,
        wing: &SurfaceParts,
    ) -> Result<Self, PartsError> {
        let construction = brief.style.construction(&brief.properties);
        let construction = construction.map_err(SizingError::from)?;
        let (design, flown) = (&aircraft.design, &aircraft.flown);
        let loads = brief.rules.loads(&brief.mission, flown.airspeed);
        let sizes = sized_body(design, &construction, &loads, flown.takeoff_mass);
        let walls = Walls::new(brief, &construction.body, &sizes)?;
        let top = under_wing(wing, 0.5 * design.body.width);
        let boom = Axis::of_boom(design, top - walls.top());
        let fuselage = Fuselage {
            brief,
            aircraft,
            hull: Hull::new(&design.body, walls, top, boom)?,
            sizes,
            construction,
            boom,
        };
        // Parts that fill their place, so that no other part may reach into it.
        let mut solids = Vec::new();
        if let Some(axis) = boom {
            solids.push(fuselage.boom(axis)?);
        }
        solids.extend(match walls {
            Walls::Shell(_) => fuselage.shell_mounts()?,
            Walls::Truss {
                longeron,
                upright,
                level,
            } => fuselage.plates(longeron, upright, level)?,
        });
        let airframe = solids.len();
        solids.extend(fuselage.equipment(models)?);
        apart(&solids)?;
        let mut parts = match walls {
            Walls::Shell(wall) => fuselage.shell(wall, &solids)?,
            Walls::Truss {
                longeron,
                upright,
                level,
            } => fuselage.truss(longeron, [upright, level])?,
        };
        let equipment = solids.split_off(airframe);
        parts.extend(solids);
        parts.extend(fuselage.gear()?);
        Ok(Self { parts, equipment })
    }

    /// Mass of each line of the mass list that has airframe parts here.
    pub fn masses(&self) -> BTreeMap<&str, f64> {
        masses(&self.parts)
    }

    /// The text of a STEP file with every solid.
    pub fn step(&self) -> String {
        step_of("body", self.parts.iter().chain(&self.equipment))
    }
}

impl Fuselage<'_> {
    fn property(&self, name: &str) -> Result<f64, PartsError> {
        let value = self.brief.properties.get(name);
        Ok(value.map_err(SizingError::from)?)
    }

    /// Stock thickness and density of a plate of the mass list.
    fn plate(&self, name: &str) -> [f64; 2] {
        let plates = &self.construction.body.plates;
        let plate = plates.iter().find(|plate| plate.name == name);
        let plate = plate.expect("every body has this plate");
        [plate.thickness, plate.density]
    }

    /// A part of the body, at the mass that it has when finished.
    fn part(&self, name: String, line: &str, density: f64, (solid, frame): Shape) -> Part {
        let density = density * self.construction.allowances.as_built;
        Part::new(name, format!("body {line}"), density, solid, frame)
    }
}

/// Height of the lowest point of the wing over a body that reaches `out` to either side.
fn under_wing(wing: &SurfaceParts, out: f64) -> f64 {
    let sections = wing.parts.iter().flat_map(|part| {
        let own = part.solid.0.iter().map(|section| section.y);
        let own = own.filter(move |y| (0.0..out).contains(y));
        own.chain([out]).filter_map(|y| part.solid.at(y))
    });
    let edges = sections.flat_map(|section| section.loops).flatten();
    let heights = edges.flat_map(|edge| edge.0).map(|point| point[1]);
    heights.fold(0.0, f64::min)
}

/// A solid through sections at places along the body. Their points are to the left and up.
fn along_x(places: &[f64], loops: impl Fn(f64) -> Vec<Vec<Edge>>) -> Shape {
    let sections = places.iter().map(|&x| Section {
        y: x,
        loops: loops(x),
    });
    let frame = Frame::along([0.0; 3], [1.0, 0.0, 0.0]);
    (Loft(sections.collect()), frame)
}

/// Lowest and highest x, y, and z that a part reaches.
fn bounds(part: &Part) -> [[f64; 3]; 2] {
    let mut bounds = [[f64::MAX; 3], [f64::MIN; 3]];
    for section in &part.solid.0 {
        for &[x, z] in section.loops.iter().flatten().flat_map(|edge| &edge.0) {
            let point = part.frame.point([x, section.y, z]);
            for axis in 0..3 {
                bounds[0][axis] = bounds[0][axis].min(point[axis]);
                bounds[1][axis] = bounds[1][axis].max(point[axis]);
            }
        }
    }
    bounds
}

/// Parts may touch.
const TOUCHING: f64 = 1e-7;

/// Refuses parts whose boxes overlap.
fn apart(parts: &[Part]) -> Result<(), PartsError> {
    for (index, part) in parts.iter().enumerate() {
        let [low, high] = bounds(part);
        for other in &parts[..index] {
            let [from, to] = bounds(other);
            if (0..3).all(|i| low[i] < to[i] - TOUCHING && from[i] < high[i] - TOUCHING) {
                return Err(PartsError::Overlap {
                    first: other.name.clone(),
                    second: part.name.clone(),
                    distance: low[0].max(from[0]),
                });
            }
        }
    }
    Ok(())
}

/// `component` is the start of its lines in the mass list.
fn misfit(component: &'static str, part: &'static str, distance: f64) -> PartsError {
    PartsError::DoesNotFit {
        component,
        part,
        distance,
    }
}
