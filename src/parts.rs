//! The wing of a finished aircraft as parts that you can build.
//!
//! Sizing works with a mass for each kind of part. [`WingParts`] turns the wing into whole parts
//! with a shape, from the same numbers. Every solid gives its own mass.

mod loft;
mod profile;
mod step;

use std::collections::BTreeMap;

use serde::Serialize;
use thiserror::Error;

use crate::corrections::{BetterNumber, Quantity, refine};
use crate::design::Concept;
use crate::mass::SourceId;
use crate::sizing::{Aircraft, Brief, Models, Outcome, SizingError, Unknowns, evaluate};
use crate::structure::{Core, Ribs, SkinSupport, SparSection, SurfaceConstruction, WingStyle};
use loft::{Edge, Loft, Point, Section, closed};
use profile::{Profile, Side, bisect};

#[derive(Debug, Clone, PartialEq, Error)]
pub enum PartsError {
    #[error(transparent)]
    Sizing(#[from] SizingError),
    #[error("the {part} does not fit into the wing {distance:.3} m from the middle")]
    DoesNotFit { part: &'static str, distance: f64 },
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
    pub wing: WingParts,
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
    for (line, _) in WingParts::new(brief, ideal)?.masses() {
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
        let wing = WingParts::new(&brief, &aircraft)?;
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
    let wing = WingParts::new(&found.brief, &aircraft)?;
    Ok(Built {
        aircraft: *aircraft,
        wing,
    })
}

/// Share of a layer that counts as none.
const ROUNDING: f64 = 1e-6;

/// The wing as parts. Coordinates are in metres from the nose, x aft, y to the right, and z up,
/// with the chord at the wing root level.
///
/// The wing has the shape to build, with [`build_washout`](crate::structure::WingFlex) and with
/// its tips lower by `tip_rise`. The covering, the edges, the hinges, and the joints have no shape
/// here.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct WingParts {
    /// Each solid of the wing.
    pub parts: Vec<WingPart>,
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
pub struct WingPart {
    pub name: String,
    /// Line of the mass list that the part belongs to.
    pub line: String,
    pub mass: f64,
    pub volume: f64,
    pub centre: [f64; 3],
    #[serde(skip)]
    solid: Loft,
}

/// One spar cap at a distance from the middle of the wing.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct CapSize {
    pub distance: f64,
    pub width: f64,
    pub height: f64,
}

/// Each half of the wing has this many stretches with straight edges.
const STRETCHES: usize = 4;

impl WingParts {
    /// The parts of the wing of an aircraft that was sized for `brief`.
    pub fn new(brief: &Brief, aircraft: &Aircraft) -> Result<Self, PartsError> {
        Layout::new(brief, aircraft)?.parts()
    }

    /// Mass of each line of the mass list that has parts here.
    pub fn masses(&self) -> BTreeMap<&str, f64> {
        let mut masses = BTreeMap::new();
        for part in &self.parts {
            *masses.entry(&*part.line).or_insert(0.0) += part.mass;
        }
        masses
    }

    /// The text of a STEP file with every solid.
    pub fn step(&self) -> String {
        let solids = self.parts.iter();
        step::write("wing", solids.map(|part| (part.name.as_str(), &part.solid)))
    }
}

/// A sheet that a part is cut from or laid up with.
struct Sheet {
    name: &'static str,
    thickness: f64,
    density: f64,
}

/// What the wing is made of, and where its parts go.
struct Layout<'a> {
    aircraft: &'a Aircraft,
    /// Density of the caps.
    cap_density: f64,
    ribs: Option<Ribs>,
    foam_core: Option<f64>,
    skin_name: &'static str,
    /// Finished mass divided by planned mass.
    as_built: f64,
    rib_thickness: f64,
    /// Of the skin, from the outside.
    skin: Vec<Sheet>,
    /// Of the web in each stretch, from the front.
    webs: [Vec<Sheet>; STRETCHES],
    /// Width of a cap divided by its height, where the wing has room for it.
    cap_shape: f64,
    /// Rear end of the skin, divided by chord. The caps of a wing with ribs lie behind it, flush
    /// with the outside. `None` for a skin all around, with the caps inside it.
    skin_end: Option<f64>,
    /// Where the airfoil is thickest, divided by chord.
    thickest: f64,
    caps: Vec<CapSize>,
}

/// Which end of the wing section a rib or a core fills.
#[derive(Clone, Copy, PartialEq)]
enum End {
    Front,
    Rear,
}

/// Loops around a solid, as in [`Section::loops`].
type Loops = Vec<Vec<Edge>>;

impl<'a> Layout<'a> {
    fn new(brief: &Brief, aircraft: &'a Aircraft) -> Result<Self, PartsError> {
        let properties = &brief.properties;
        let construction = brief
            .style
            .construction(properties)
            .map_err(SizingError::from)?;
        let SurfaceConstruction {
            spar: Some(spar),
            sized_skin: Some(skin),
            ribs,
            foam_core,
            ..
        } = construction.wing
        else {
            unreachable!("every wing has a spar and a sized skin")
        };
        // Half of a laminate lies on each side of its core.
        let layers = |laminate: f64, density: f64, core: Option<Core>| match core {
            None => vec![sheet("", laminate, density)],
            Some(core) => vec![
                sheet(" outer face", 0.5 * laminate, density),
                sheet(" core", core.thickness, core.density),
                sheet(" inner face", 0.5 * laminate, density),
            ],
        };
        let skin_core = match skin.support {
            SkinSupport::SandwichOnRibs { core, .. } => Some(core),
            SkinSupport::Foam { .. } | SkinSupport::RibsOnly => None,
        };
        // One thickness from each place to the next, enough for the thickest web between them.
        let stations = &aircraft.wing_flex.spar;
        let count = (stations.len() - 1) / STRETCHES;
        let webs = std::array::from_fn(|stretch| {
            let own = &stations[stretch * count..=(stretch + 1) * count];
            let thickest = own.iter().map(|station| station.web_thickness);
            // Webs from stock differ by half of the thinnest one.
            let step = 0.5 * spar.minimum_web_thickness;
            let laminate = step * (thickest.fold(0.0, f64::max) / step - ROUNDING).ceil();
            layers(laminate, spar.web_laminate.density, spar.web_core)
        });
        let shape = &aircraft.design.wing;
        let height = |x: &f64| {
            let sides = shape
                .airfoil
                .sides(*x, shape.camber, shape.surface.thickness_ratio);
            sides[0] - sides[1]
        };
        let along_chord = (1..100).map(|i| f64::from(i) / 100.0);
        let mut layout = Self {
            aircraft,
            as_built: construction.allowances.as_built,
            rib_thickness: properties
                .get("practice.rib_thickness")
                .map_err(SizingError::from)?,
            skin: layers(aircraft.design.wing.skin, skin.laminate.density, skin_core),
            webs,
            // As the smallest caps, a square stick or a strip of 5 mm by 0.4 mm.
            cap_shape: match brief.style.wing {
                WingStyle::WoodRibs => 1.0,
                WingStyle::CarbonSparRibs | WingStyle::Shell => 12.5,
            },
            skin_end: (skin.coverage < 1.0).then_some(skin.coverage),
            thickest: along_chord
                .max_by(|a, b| height(a).total_cmp(&height(b)))
                .expect("there are places along the chord"),
            caps: vec![],
            cap_density: spar.caps.density,
            ribs,
            foam_core,
            skin_name: skin.name,
        };
        layout.caps = layout.sized_caps()?;
        Ok(layout)
    }

    fn half_span(&self) -> f64 {
        0.5 * self.aircraft.design.wing.surface.span
    }

    fn profile(&self, distance: f64) -> Profile<'_> {
        let wing = &self.aircraft.design.wing;
        let chord = wing.surface.chord_at(distance / self.half_span());
        Profile {
            airfoil: &wing.airfoil,
            chord,
            thickest: self.thickest * chord,
            camber: wing.camber,
            thickness_ratio: wing.surface.thickness_ratio,
        }
    }

    /// Puts a loop at its place in the built wing, `y` to the right. Its shape is that of the wing
    /// at `distance` from the middle.
    fn section(&self, distance: f64, y: f64, loops: &Loops) -> Section {
        let (wing, flex) = (&self.aircraft.design.wing, &self.aircraft.wing_flex);
        let share = distance / self.half_span();
        let (sin, cos) = (flex.build_washout * share).sin_cos();
        let quarter = 0.25 * wing.surface.chord_at(share);
        let place = |[x, z]: Point| {
            let x = x - quarter;
            [
                wing.x + x * cos - z * sin,
                x * sin + z * cos - flex.tip_rise * share,
            ]
        };
        let moved = |edges: &Vec<Edge>| edges.iter().map(|edge| edge.moved(place)).collect();
        Section {
            y,
            loops: loops.iter().map(moved).collect(),
        }
    }

    /// Places of the sections along one half.
    fn places(&self) -> [f64; STRETCHES + 1] {
        std::array::from_fn(|i| self.half_span() * i as f64 / STRETCHES as f64)
    }

    /// Thickness of the web, all layers together. Where it changes, this is the larger one.
    fn web_thickness(&self, distance: f64) -> f64 {
        let stretch = (distance / self.half_span() * STRETCHES as f64 - ROUNDING).ceil() as usize;
        thickness(&self.webs[stretch.clamp(1, STRETCHES) - 1])
    }

    /// From the outside to a cap.
    fn cap_inset(&self) -> f64 {
        self.skin_end.map_or(thickness(&self.skin), |_| 0.0)
    }

    /// Middle of a cap and of the web, behind the leading edge.
    fn spar_x(&self, profile: &Profile, cap: &CapSize) -> f64 {
        match self.skin_end {
            Some(end) => end * profile.chord + 0.5 * cap.width,
            None => profile.thickest,
        }
    }

    fn cap_at(&self, distance: f64) -> CapSize {
        cap_between(&self.caps, distance)
    }

    /// How many times as strong and as stiff the caps are as the spar that sizing asks for.
    fn cap_reserve(&self, cap: &CapSize, needed: &SparSection<f64>) -> f64 {
        let profile = self.profile(cap.distance);
        let depth = profile.height(self.spar_x(&profile, cap), self.cap_inset()) - cap.height;
        let depth = depth.max(0.0) / needed.depth;
        cap.width * cap.height * depth.min(depth * depth) / needed.cap_area
    }

    /// Caps that carry at least what the spar of the sizing does, everywhere.
    fn sized_caps(&self) -> Result<Vec<CapSize>, PartsError> {
        /// Of the airfoil thickness.
        const HIGHEST_CAP: f64 = 0.1;
        const ROUNDS: usize = 20;
        let stations = &self.aircraft.wing_flex.spar;
        let with_area = |distance: f64, area: f64| {
            let profile = self.profile(distance);
            let highest = HIGHEST_CAP * profile.thickness_ratio * profile.chord;
            let height = (area / self.cap_shape).sqrt().min(highest);
            let width = (area / height).max(2.0 * self.web_thickness(distance));
            CapSize {
                distance,
                width,
                height: area / width,
            }
        };
        let mut caps = Vec::new();
        for distance in self.places() {
            let at = (distance / self.half_span() * (stations.len() - 1) as f64).round() as usize;
            let needed = &stations[at];
            let mut cap = with_area(distance, needed.cap_area);
            for _ in 0..ROUNDS {
                let reserve = self.cap_reserve(&cap, needed);
                if reserve <= 0.0 {
                    return Err(PartsError::DoesNotFit {
                        part: "spar",
                        distance,
                    });
                }
                let area = (cap.width * cap.height / reserve).max(needed.cap_area);
                cap = with_area(distance, area);
            }
            caps.push(cap);
        }
        // Between two places a straight cap can have a little less than it needs. A wider one
        // lies farther back, where the wing may be thinner, so once is not enough.
        for _ in 0..ROUNDS {
            let reserves = stations.iter().map(|needed| {
                let distance = needed.fraction * self.half_span();
                (
                    self.cap_reserve(&cap_between(&caps, distance), needed),
                    distance,
                )
            });
            let (least, distance) = reserves
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .expect("the spar has stations");
            if least <= 0.0 {
                let part = "spar";
                return Err(PartsError::DoesNotFit { part, distance });
            }
            if least > 1.0 - ROUNDING {
                break;
            }
            for cap in &mut caps {
                cap.width /= least;
            }
        }
        Ok(caps)
    }

    fn parts(self) -> Result<WingParts, PartsError> {
        let mut parts = Vec::new();
        for side in [Side::Upper, Side::Lower] {
            let name = match side {
                Side::Upper => "upper cap",
                Side::Lower => "lower cap",
            };
            let caps = self.along(&self.places(), |distance| {
                Ok(vec![self.cap(side, distance)])
            })?;
            parts.extend(self.pair(name, "wing spar", self.cap_density, caps));
        }
        for (stretch, layers) in self.webs.iter().enumerate() {
            let places = &self.places()[stretch..=stretch + 1];
            let mut front = -0.5 * thickness(layers);
            for sheet in layers {
                let ends = [front, front + sheet.thickness];
                let web = self.along(places, |distance| Ok(vec![self.web_loop(distance, ends)]))?;
                let name = format!("web{} {}", sheet.name, stretch + 1);
                parts.extend(self.pair(&name, "wing spar", sheet.density, web));
                front += sheet.thickness;
            }
        }
        self.skin_parts(&mut parts)?;
        if let Some(density) = self.foam_core {
            for (end, name) in [(End::Front, "front core"), (End::Rear, "rear core")] {
                let core = self.along(&self.places(), |distance| {
                    let core = self.filling(end, distance);
                    let part = "core";
                    Ok(vec![core.ok_or(PartsError::DoesNotFit { part, distance })?])
                })?;
                parts.extend(self.pair(name, "wing foam core", density, core));
            }
        }
        let (ribs, rib_spacing) = self.rib_parts(&mut parts)?;
        Ok(WingParts {
            parts,
            web_thicknesses: self.webs.each_ref().map(|web| thickness(web)),
            ribs,
            rib_spacing,
            caps: self.caps,
        })
    }

    /// A solid through some places on the right half of the wing.
    fn along(
        &self,
        places: &[f64],
        loops: impl Fn(f64) -> Result<Loops, PartsError>,
    ) -> Result<Loft, PartsError> {
        let sections = places
            .iter()
            .map(|&distance| Ok(self.section(distance, distance, &loops(distance)?)));
        Ok(Loft(sections.collect::<Result<_, PartsError>>()?))
    }

    /// A solid of the right half, and the same on the left.
    fn pair(&self, name: &str, line: &str, density: f64, solid: Loft) -> [WingPart; 2] {
        let left = solid.mirrored();
        [("right", solid), ("left", left)]
            .map(|(side, solid)| self.part(format!("{side} {name}"), line, density, solid))
    }

    fn part(&self, name: String, line: &str, density: f64, solid: Loft) -> WingPart {
        let (volume, centre) = solid.volume();
        WingPart {
            name,
            line: line.to_owned(),
            mass: volume * density * self.as_built,
            volume,
            centre,
            solid,
        }
    }

    fn cap(&self, side: Side, distance: f64) -> Vec<Edge> {
        let (profile, cap) = (self.profile(distance), self.cap_at(distance));
        let x = self.spar_x(&profile, &cap);
        let ends = [x - 0.5 * cap.width, x + 0.5 * cap.width];
        let outside = profile.side(side, ends, self.cap_inset());
        let inside = self.under_cap(&profile, &cap, side, ends).reversed();
        closed(vec![outside, inside])
    }

    /// The face of a cap that looks into the wing, between two places along the chord.
    fn under_cap(&self, profile: &Profile, cap: &CapSize, side: Side, ends: [f64; 2]) -> Edge {
        let inwards = match side {
            Side::Upper => -cap.height,
            Side::Lower => cap.height,
        };
        let outside = profile.side(side, ends, self.cap_inset());
        outside.moved(|[x, z]| [x, z + inwards])
    }

    /// `ends` are measured from the middle of the web.
    fn web_loop(&self, distance: f64, ends: [f64; 2]) -> Vec<Edge> {
        let (profile, cap) = (self.profile(distance), self.cap_at(distance));
        let x = self.spar_x(&profile, &cap);
        let ends = ends.map(|end| x + end);
        let under = |side| self.under_cap(&profile, &cap, side, ends);
        closed(vec![under(Side::Lower), under(Side::Upper)])
    }

    /// The space of a core or a rib in front of the web or behind it. `None` where it is too thin.
    fn filling(&self, end: End, distance: f64) -> Option<Vec<Edge>> {
        let (profile, cap) = (self.profile(distance), self.cap_at(distance));
        let x = self.spar_x(&profile, &cap);
        let (web, cap_end) = (0.5 * self.web_thickness(distance), 0.5 * cap.width);
        let (inset, least) = self.space(end);
        let under = |side, ends| self.under_cap(&profile, &cap, side, ends);
        let sides = [Side::Lower, Side::Upper];
        let [front, rear] = profile.inside(inset, least)?;
        let (own, spar) = match end {
            End::Front => ([front, x - cap_end], [x - cap_end, x - web]),
            End::Rear => ([x + cap_end, rear], [x + web, x + cap_end]),
        };
        if own[0] >= own[1] {
            return None;
        }
        let [low, high] = sides.map(|side| profile.side(side, own, inset));
        let [low_spar, high_spar] = sides.map(|side| under(side, spar));
        Some(closed(match end {
            End::Front => vec![low, low_spar, high_spar, high],
            End::Rear => vec![low_spar, low, high, high_spar],
        }))
    }

    /// Distance from the outside to a core or a rib, and the least height of its end.
    fn space(&self, end: End) -> (f64, f64) {
        /// The front and rear edge of the wing are 6 mm high or more where they meet a rib.
        const RIB_END: f64 = 0.004;
        match self.skin_end {
            None => (thickness(&self.skin), LEAST_CORE),
            Some(_) if end == End::Rear => (0.0, RIB_END),
            Some(_) => (thickness(&self.skin), RIB_END),
        }
    }

    fn skin_parts(&self, parts: &mut Vec<WingPart>) -> Result<(), PartsError> {
        let line = format!("wing {}", self.skin_name);
        let mut inset = 0.0;
        for sheet in &self.skin {
            let ends = [inset, inset + sheet.thickness];
            let solid = self.along(&self.places(), |distance| self.skin_loops(distance, ends))?;
            let name = format!("{}{}", self.skin_name, sheet.name);
            parts.extend(self.pair(&name, &line, sheet.density, solid));
            inset += sheet.thickness;
        }
        Ok(())
    }

    /// A layer of skin between two distances from the outside.
    fn skin_loops(&self, distance: f64, [outer, inner]: [f64; 2]) -> Result<Loops, PartsError> {
        let profile = self.profile(distance);
        let inside = |inset| {
            let part = "skin";
            let space = profile.inside(inset, LEAST_CORE);
            space.ok_or(PartsError::DoesNotFit { part, distance })
        };
        let [front, rear] = inside(inner)?;
        let end = self.skin_end.map(|end| end * profile.chord);
        // From the rear below, around the nose, to the rear above.
        let within = |[front, rear]: [f64; 2], inset| {
            [Side::Upper, Side::Lower].map(|side| profile.side(side, [front, rear], inset))
        };
        let Some(end) = end else {
            let [upper, lower] = within([front, rear], inner);
            let hole = closed(vec![upper.reversed(), lower.reversed()]);
            return Ok(vec![
                closed(profile.around_nose(profile.chord).to_vec()),
                hole,
            ]);
        };
        let mut edges = if outer == 0.0 {
            profile.around_nose(end).to_vec()
        } else {
            within([inside(outer)?[0], end], outer).to_vec()
        };
        let [upper, lower] = within([front, end], inner);
        edges.extend([lower.reversed(), upper.reversed()]);
        Ok(vec![closed(edges)])
    }

    /// Adds the ribs, and gives their count and spacing.
    fn rib_parts(&self, parts: &mut Vec<WingPart>) -> Result<(usize, Option<f64>), PartsError> {
        let Some(ribs) = self.ribs else {
            return Ok((0, None));
        };
        let bays = (self.half_span() / ribs.spacing).ceil();
        let spacing = self.half_span() / bays;
        let density = ribs.layup.areal_mass / self.rib_thickness;
        let bays = bays as usize;
        for index in 0..=bays {
            let distance = spacing * index as f64;
            // The last rib ends with the wing.
            let middle = distance.min(self.half_span() - 0.5 * self.rib_thickness);
            let ends = [-0.5, 0.5].map(|share| middle + share * self.rib_thickness);
            for (name, loops) in self.rib(middle, ribs.solid_fraction)? {
                let solid = Loft(ends.map(|y| self.section(middle, y, &loops)).to_vec());
                let line = "wing ribs";
                if index == 0 {
                    parts.push(self.part(format!("middle rib {name}"), line, density, solid));
                } else {
                    parts.extend(self.pair(&format!("rib {index} {name}"), line, density, solid));
                }
            }
        }
        Ok((2 * bays + 1, Some(spacing)))
    }

    /// The pieces of a rib with their names. A hole in each leaves `solid_fraction` of the airfoil
    /// section. There is no front piece where the skin fills the nose.
    fn rib(
        &self,
        distance: f64,
        solid_fraction: f64,
    ) -> Result<Vec<(&'static str, Loops)>, PartsError> {
        /// Least width of the material around a hole.
        const LEAST_RIM: f64 = 0.003;
        let profile = self.profile(distance);
        let front = self.filling(End::Front, distance);
        let part = "rib";
        let rear = self
            .filling(End::Rear, distance)
            .ok_or(PartsError::DoesNotFit { part, distance })?;
        let front = front.map(|outline| ("front", End::Front, outline));
        let pieces: Vec<_> = front
            .into_iter()
            .chain([("rear", End::Rear, rear)])
            .collect();
        let with_rim = |rim: f64| -> Vec<(&'static str, Loops)> {
            let piece = |(name, end, outline): &(&'static str, End, Vec<Edge>)| {
                let hole = self.hole(*end, distance, rim);
                (*name, [outline.clone()].into_iter().chain(hole).collect())
            };
            pieces.iter().map(piece).collect()
        };
        let area = |loops: Loops| Section { y: 0.0, loops }.moments()[0];
        let whole = area(vec![closed(profile.around_nose(profile.chord).to_vec())]);
        let highest = profile.thickness_ratio * profile.chord;
        let rim = bisect(LEAST_RIM, highest, |rim| {
            let areas = with_rim(rim).into_iter().map(|(_, loops)| area(loops));
            areas.sum::<f64>() >= solid_fraction * whole
        });
        Ok(with_rim(rim))
    }

    /// `None` where there is no room for a hole.
    fn hole(&self, end: End, distance: f64, rim: f64) -> Option<Vec<Edge>> {
        /// Height of the ends of a hole, and its least length.
        const LEAST_HOLE: f64 = 0.004;
        let (profile, cap) = (self.profile(distance), self.cap_at(distance));
        let x = self.spar_x(&profile, &cap);
        let inset = self.space(end).0 + rim;
        let [front, rear] = profile.inside(inset, LEAST_HOLE)?;
        let from_spar = (0.5 * cap.width).max(0.5 * self.web_thickness(distance) + rim);
        let ends = match end {
            End::Front => [front, x - from_spar],
            End::Rear => [x + from_spar, rear],
        };
        (ends[1] - ends[0] >= LEAST_HOLE).then(|| {
            let [upper, lower] =
                [Side::Upper, Side::Lower].map(|side| profile.side(side, ends, inset).reversed());
            closed(vec![upper, lower])
        })
    }
}

/// The cap at a distance from the middle of the wing. `caps` has one at each place.
fn cap_between(caps: &[CapSize], distance: f64) -> CapSize {
    let pair = caps.windows(2).find(|pair| distance <= pair[1].distance);
    let pair = pair.unwrap_or(&caps[STRETCHES - 1..]);
    let share = (distance - pair[0].distance) / (pair[1].distance - pair[0].distance);
    let between = |a: f64, b: f64| a + share * (b - a);
    CapSize {
        distance,
        width: between(pair[0].width, pair[1].width),
        height: between(pair[0].height, pair[1].height),
    }
}

/// Least height inside a skin that foam still fills.
const LEAST_CORE: f64 = 0.0005;

fn sheet(name: &'static str, thickness: f64, density: f64) -> Sheet {
    Sheet {
        name,
        thickness,
        density,
    }
}

fn thickness(sheets: &[Sheet]) -> f64 {
    sheets.iter().map(|sheet| sheet.thickness).sum()
}

#[cfg(test)]
mod tests;
