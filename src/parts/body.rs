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
use crate::design::Motors;
use crate::sizing::{Aircraft, Brief, Models, SizingError};
use crate::structure::{BodySizes, Construction, Plate, sized_body};
use boom::Axis;
use hull::{Hull, Walls};

/// The body of an aircraft as parts, with its boom and landing gear. Coordinates are in metres
/// from the nose, x aft, y to the right, and z up, with the chord at the wing root level. The wing
/// sits on the body, and the tail on the boom.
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
    motors: Motors,
    construction: Construction,
    hull: Hull,
    /// What the loads ask of the body.
    sizes: BodySizes<f64>,
    boom: Option<Axis>,
    /// The front and rear end of the mount of the wing.
    wing_mount: [f64; 2],
}

impl BodyParts {
    /// The parts of an aircraft that was sized for `brief`, under its `wing`.
    pub fn new(
        brief: &Brief,
        models: &Models,
        aircraft: &Aircraft,
        motors: Motors,
        wing: &SurfaceParts,
    ) -> Result<Self, PartsError> {
        let construction = brief.style.construction(&brief.properties);
        let construction = construction.map_err(SizingError::from)?;
        let (design, flown) = (&aircraft.design, &aircraft.flown);
        let loads = brief.rules.loads(&brief.mission, flown.airspeed);
        let (sizes, boom_wall) = sized_body(design, &construction, &loads, flown.takeoff_mass);
        let walls = Walls::new(brief, &construction.body, &sizes)?;
        let top = under_wing(wing, 0.5 * design.body.width);
        let boom = Axis::of_boom(design, top - walls.top());
        let wing_mount = [-0.5, 0.5].map(|side| design.wing.x + side * design.body.width);
        if wing_mount[0] < 0.0 || wing_mount[1] > design.body.length {
            return Err(misfit("body", "mount", design.wing.x));
        }
        let fuselage = Fuselage {
            brief,
            aircraft,
            motors,
            hull: Hull::new(&design.body, walls, top, boom)?,
            sizes,
            construction,
            boom,
            wing_mount,
        };
        // Parts that fill their place, so that no other part may reach into it.
        let mut solids = Vec::new();
        if let (Some(axis), Some(wall)) = (boom, boom_wall) {
            solids.push(fuselage.boom(axis, wall)?);
        }
        solids.extend(match walls {
            Walls::Shell(_) => fuselage.shell_mounts()?,
            Walls::Truss(sticks) => fuselage.plates(sticks)?,
        });
        let airframe = solids.len();
        solids.extend(fuselage.equipment(models)?);
        apart(&solids)?;
        let mut parts = match walls {
            Walls::Shell(wall) => fuselage.shell(wall, &solids)?,
            Walls::Truss(sticks) => fuselage.truss(sticks),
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

    fn plate(&self, name: &str) -> &Plate {
        let mut plates = self.construction.body.plates.iter();
        let plate = plates.find(|plate| plate.name == name);
        plate.expect("every body has this plate")
    }

    /// A part of the body, at the mass that it has when finished.
    fn part(&self, name: String, line: &str, density: f64, (solid, frame): Shape) -> Part {
        let density = density * self.construction.allowances.as_built;
        Part::new(name, format!("body {line}"), density, solid, frame)
    }

    /// A part from the material of a plate.
    fn cut_from(&self, plate: &str, name: &str, solid: Shape) -> Part {
        self.part(name.to_owned(), plate, self.plate(plate).density, solid)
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
    (Loft(sections.collect()), Frame::AFT)
}

/// Lowest and highest x, y, and z that a part reaches.
pub(super) fn bounds(part: &Part) -> [[f64; 3]; 2] {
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
        origin: "nose",
    }
}
