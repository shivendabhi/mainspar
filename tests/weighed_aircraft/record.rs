//! Reads the aircraft in `data/aircraft/`.

use std::path::{Path, PathBuf};

use mainspar::aero::Airfoil;
use mainspar::design::{
    Battery, Body, Boom, Design, Motor, Power, Propeller, Surface, Tail, Taper, Wing,
};
use mainspar::loads::{LoadRequirements, WingStiffness};
use mainspar::structure::{BodyStyle, TailStyle, WingStyle};
use serde::Deserialize;
use serde::de::DeserializeOwned;

/// The contents of `airframe.toml`, in SI units.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Airframe {
    #[serde(rename = "note", default)]
    _note: String,
    pub style: Styles,
    pub wing: WingShape,
    pub tail: TailShape,
    pub body: BodyShape,
    pub loads: Loads,
    pub mass: Masses,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Styles {
    pub wing: WingStyle,
    pub tail: TailStyle,
    /// Left out when no style matches.
    pub body: Option<BodyStyle>,
    pub landing_gear: bool,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WingShape {
    span: f64,
    root_chord: f64,
    tip_chord: f64,
    thickness_ratio: f64,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TailShape {
    arm: f64,
    vee: Option<Panel>,
    horizontal: Option<Panel>,
    vertical: Option<Panel>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct Panel {
    span: f64,
    chord: f64,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BodyShape {
    length: f64,
    width: f64,
    height: f64,
    nose: Option<TaperShape>,
    cone: Option<TaperShape>,
    boom: Option<BoomShape>,
}

/// `end` is the size at the end of the body, divided by the full size.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct TaperShape {
    length: f64,
    end: f64,
}

impl BodyShape {
    /// The middle of the bodies whose reports show an end stands in for one that does not.
    fn tapers(&self) -> [Taper<f64>; 2] {
        let size = self.width.max(self.height);
        [(self.nose, 0.71, 0.46), (self.cone, 1.92, 0.47)].map(|(shape, length, end)| {
            let shape = shape.unwrap_or(TaperShape {
                length: length * size,
                end,
            });
            Taper {
                length: shape.length,
                end: shape.end,
            }
        })
    }
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct BoomShape {
    count: u32,
    length: f64,
    diameter: f64,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Loads {
    limit_factor: f64,
    safety_factor: f64,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Masses {
    /// On the scale, but not part of the airframe.
    pub equipment: f64,
    /// Carried in flight, but not on the scale.
    pub payload: f64,
    /// Given when the scale held only the structure.
    pub takeoff: Option<f64>,
}

/// The `[airframe]` table of `measured.toml`, in kilograms.
#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Parts {
    #[serde(rename = "note", default)]
    _note: String,
    pub wing: Option<f64>,
    pub tail: Option<f64>,
    pub body: Option<f64>,
    #[serde(rename = "boom")]
    _boom: Option<f64>,
    pub landing_gear: Option<f64>,
}

impl From<Panel> for Surface<f64> {
    fn from(panel: Panel) -> Self {
        Self {
            span: panel.span,
            root_chord: panel.chord,
            tip_chord: panel.chord,
            thickness_ratio: 0.09,
        }
    }
}

impl Airframe {
    pub fn design(&self, skin: f64) -> Design<f64> {
        let (surface, fin) = match (self.tail.vee, self.tail.horizontal, self.tail.vertical) {
            (Some(vee), None, None) => (vee, None),
            (None, Some(horizontal), Some(vertical)) => (horizontal, Some(vertical.into())),
            _ => panic!("a tail is either `vee`, or `horizontal` with `vertical`"),
        };
        let [nose, cone] = self.body.tapers();
        Design {
            wing: Wing {
                surface: Surface {
                    span: self.wing.span,
                    root_chord: self.wing.root_chord,
                    tip_chord: self.wing.tip_chord,
                    thickness_ratio: self.wing.thickness_ratio,
                },
                airfoil: Airfoil::generic(),
                x: self.body.length * 0.4,
                camber: 0.0,
                washout: 0.0,
                skin,
            },
            tail: Tail {
                surface: surface.into(),
                // The mass does not depend on it.
                dihedral: 0.0,
                fin,
                arm: self.tail.arm,
                height: 0.0,
            },
            body: Body {
                length: self.body.length,
                width: self.body.width,
                height: self.body.height,
                nose,
                cone,
                boom: self.body.boom.map(|boom| Boom {
                    count: boom.count,
                    length: boom.length,
                    front_diameter: boom.diameter,
                    rear_diameter: boom.diameter,
                }),
            },
            landing_gear: None,
            power: Power {
                motor: Motor {
                    mass: 0.0,
                    torque_constant: 0.0,
                },
                propeller: Propeller {
                    diameter: 0.0,
                    pitch: 0.0,
                },
                battery: Battery {
                    mass: 0.0,
                    voltage: 0.0,
                },
            },
        }
    }

    pub fn requirements(&self) -> LoadRequirements {
        LoadRequirements {
            manoeuvre_factor: self.loads.limit_factor,
            // Fast enough that stall never caps the load factor.
            airspeed: 100.0,
            air_density: 1.225,
            gust_speed: 0.0,
            safety_factor: self.loads.safety_factor,
            landing_factor: 4.0,
            wing_max_lift: 1.4,
            tail_max_lift: 0.8,
            max_tip_deflection: None,
            wing_stiffness: WingStiffness::calculated(),
        }
    }
}

fn folder() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("data/aircraft")
}

/// Every aircraft with an `airframe.toml`, in order of name.
pub fn airframes() -> Vec<(String, Airframe)> {
    let mut names: Vec<String> = std::fs::read_dir(folder())
        .unwrap()
        .map(|entry| entry.unwrap())
        .filter(|entry| entry.path().join("airframe.toml").exists())
        .map(|entry| entry.file_name().into_string().unwrap())
        .collect();
    names.sort();
    names
        .into_iter()
        .map(|name| {
            let airframe = read(&name, "airframe.toml");
            (name, airframe)
        })
        .collect()
}

/// The parts that were weighed.
pub fn measured_parts(name: &str) -> Parts {
    let measured: toml::Table = read(name, "measured.toml");
    measured
        .get("airframe")
        .map(|parts| parts.clone().try_into().unwrap())
        .unwrap_or_default()
}

fn read<R: DeserializeOwned>(name: &str, file: &str) -> R {
    let path = folder().join(name).join(file);
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    toml::from_str(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}
