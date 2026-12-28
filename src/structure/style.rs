//! How an airframe is built, part by part.
//!
//! The loads size the spars and the booms. Every other part uses a stock size that
//! builders of small aircraft print on their drawings, from `practice` in
//! `data/materials.toml`. The parts then add up to the component.
//!
//! Stock sizes do not grow with the aircraft. The drawings are for takeoff masses
//! from about 1 kg to 17 kg, which is the range that this model covers.

use serde::Deserialize;

use crate::material::{Layup, Properties, PropertyError, Solid};
use crate::structure::{
    Allowances, BodyConstruction, BoomConstruction, Construction, CrossSection, Formers, Plate,
    PlateSize, Ribs, Skin, Spar, StressedSkin, Strip, SurfaceConstruction, Truss,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum WingStyle {
    /// Wood spar caps with a wood web, wood ribs, and film.
    WoodRibs,
    /// Carbon spar, a sandwich nose box, wood ribs, and film.
    CarbonSparRibs,
    /// Skin that carries load, over a foam core or moulded as a sandwich.
    Shell,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum TailStyle {
    /// Open wood frame under film.
    Film,
    /// Skin over a foam core, or a moulded sandwich.
    Shell,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum BodyStyle {
    /// Wood truss under film, with plywood where loads enter.
    WoodFrame,
    /// Moulded composite shell with plywood frames.
    Shell,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Style {
    pub wing: WingStyle,
    pub tail: TailStyle,
    pub body: BodyStyle,
    pub landing_gear: bool,
}

impl Style {
    /// The parts of an airframe of this style, at the stock sizes in `properties`.
    pub fn construction(&self, properties: &Properties) -> Result<Construction, PropertyError> {
        Ok(Construction {
            wing: self.wing.construction(properties)?,
            tail: self.tail.construction(properties)?,
            body: self.body.construction(properties)?,
            boom: BoomConstruction {
                laminate: Solid::named("wrapped_carbon", properties)?,
                minimum_wall: properties.get("practice.wrapped_tube_wall")?,
            },
            allowances: Allowances {
                glue: properties.get("allowance.glue")?,
                landing_gear: if self.landing_gear {
                    properties.get("allowance.landing_gear")?
                } else {
                    0.0
                },
                as_built: properties.get("allowance.as_built")?,
            },
        })
    }
}

impl WingStyle {
    /// Thinnest and thickest skin that carries load, all layers together. The thinnest is an
    /// assumption, one layer of 90 g/m2 carbon for each face, or 1/32 in balsa.
    pub(crate) fn skin_range(self) -> (f64, f64) {
        let thinnest = match self {
            Self::WoodRibs => 0.0008,
            Self::CarbonSparRibs => 0.00024,
            Self::Shell => 0.00012,
        };
        (thinnest, 10.0 * thinnest)
    }

    fn construction(self, properties: &Properties) -> Result<SurfaceConstruction, PropertyError> {
        let film = film(properties)?;
        let ribs = Some(wood_ribs(properties)?);
        let edges = wing_edges(properties)?;
        Ok(match self {
            Self::WoodRibs => SurfaceConstruction {
                spar: Some(wood_spar(properties)?),
                spar_joints: properties.get("practice.spar_joints")?,
                ribs,
                foam_core: None,
                stressed_skin: Some(StressedSkin {
                    name: SHEETING,
                    laminate: Solid::named("balsa", properties)?,
                    core: Layup::default(),
                    coverage: properties.get("practice.wood_sheeting_coverage")?,
                    stock_thickness: properties.get("practice.wood_sheeting")?,
                }),
                skins: vec![film],
                strips: edges,
            },
            Self::CarbonSparRibs => SurfaceConstruction {
                spar: Some(carbon_spar(properties)?),
                spar_joints: properties.get("practice.spar_joints")?,
                ribs,
                foam_core: None,
                stressed_skin: Some(StressedSkin {
                    name: "nose box",
                    laminate: Solid::named("carbon_laminate", properties)?,
                    core: Layup::sheet(
                        properties.get("balsa.density")?,
                        properties.get("practice.nose_box_core")?,
                    ),
                    coverage: properties.get("practice.nose_box_coverage")?,
                    stock_thickness: properties.get("practice.nose_box_skin")?,
                }),
                skins: vec![film],
                strips: edges,
            },
            Self::Shell => shell_surface(properties)?,
        })
    }
}

impl TailStyle {
    fn construction(self, properties: &Properties) -> Result<SurfaceConstruction, PropertyError> {
        Ok(match self {
            Self::Film => SurfaceConstruction {
                spar: Some(wood_spar(properties)?),
                spar_joints: 0.0,
                ribs: Some(wood_ribs(properties)?),
                foam_core: None,
                stressed_skin: None,
                skins: vec![wood_sheeting(properties)?, film(properties)?],
                strips: vec![
                    // Leading edge, trailing edge, and both sides of the hinge line.
                    Strip {
                        name: "edges",
                        linear_mass: 4.0
                            * properties.get("practice.edge_stick_area")?
                            * properties.get("balsa.density")?,
                    },
                    // Together they are twice as long as the span.
                    Strip {
                        name: "diagonals",
                        linear_mass: 2.0
                            * properties.get("practice.tail_diagonal_area")?
                            * properties.get("balsa.density")?,
                    },
                ],
            },
            Self::Shell => shell_surface(properties)?,
        })
    }
}

impl BodyStyle {
    fn construction(self, properties: &Properties) -> Result<BodyConstruction, PropertyError> {
        let plywood = properties.get("plywood.density")?;
        let plate = |name, thickness, size| {
            Ok::<_, PropertyError>(Plate {
                name,
                layup: Layup::sheet(plywood, properties.get(thickness)?),
                size,
            })
        };
        Ok(match self {
            Self::WoodFrame => BodyConstruction {
                cross_section: CrossSection::Box,
                shell: film(properties)?.layup,
                shell_joints: 0.0,
                truss: Some(Truss {
                    // Spruce at the front and balsa at the rear.
                    density: 0.5
                        * (properties.get("spruce.density")? + properties.get("balsa.density")?),
                    longeron_area: properties.get("practice.longeron_area")?,
                    web_area: properties.get("practice.truss_web_area")?,
                    bay: properties.get("practice.truss_bay")?,
                }),
                formers: None,
                plates: vec![
                    plate(
                        "body firewall and bulkhead",
                        "practice.wood_body_plate",
                        PlateSize::Section(2.0),
                    )?,
                    plate(
                        "body wing and gear mounts",
                        "practice.wood_body_plate",
                        PlateSize::Square(2.0),
                    )?,
                    Plate {
                        name: "body floor",
                        layup: Layup::sheet(
                            properties.get("balsa.density")?,
                            properties.get("practice.wood_floor")?,
                        ),
                        size: PlateSize::Floor(0.5),
                    },
                ],
            },
            Self::Shell => BodyConstruction {
                cross_section: CrossSection::Oval,
                shell: laminate("practice.shell_body_fabric", properties)?,
                shell_joints: properties.get("practice.shell_joints")?,
                truss: None,
                formers: Some(Formers {
                    spacing: properties.get("practice.frame_spacing")?,
                    layup: Layup::sheet(plywood, properties.get("practice.shell_body_plate")?),
                    solid_fraction: 0.6,
                }),
                plates: vec![plate(
                    "body wing and gear mounts",
                    "practice.shell_body_plate",
                    PlateSize::Square(2.0),
                )?],
            },
        })
    }
}

fn wood_ribs(properties: &Properties) -> Result<Ribs, PropertyError> {
    Ok(Ribs {
        spacing: properties.get("practice.rib_spacing")?,
        layup: Layup::sheet(
            properties.get("balsa.density")?,
            properties.get("practice.rib_thickness")?,
        ),
        solid_fraction: 0.6,
    })
}

/// Edges, and both sides of a hinge line that covers half the span.
fn wing_edges(properties: &Properties) -> Result<Vec<Strip>, PropertyError> {
    let balsa = properties.get("balsa.density")?;
    let edges = properties.get("practice.wing_edge_area")?;
    let hinge_stick = properties.get("practice.edge_stick_area")?;
    Ok(vec![
        Strip {
            name: "edges",
            linear_mass: edges * balsa,
        },
        Strip {
            name: "aileron hinge lines",
            linear_mass: hinge_stick * balsa,
        },
    ])
}

const SHEETING: &str = "sheeting";

fn wood_sheeting(properties: &Properties) -> Result<Skin, PropertyError> {
    Ok(Skin {
        name: SHEETING,
        layup: Layup::sheet(
            properties.get("balsa.density")?,
            properties.get("practice.wood_sheeting")?,
        ),
        coverage: properties.get("practice.wood_sheeting_coverage")?,
    })
}

fn film(properties: &Properties) -> Result<Skin, PropertyError> {
    Ok(Skin {
        name: "covering",
        layup: Layup {
            areal_mass: properties.get("film.monokote_areal_mass")?,
        },
        coverage: 1.0,
    })
}

/// The fabric that `property` names, with its resin.
fn laminate(property: &str, properties: &Properties) -> Result<Layup, PropertyError> {
    Ok(Layup::fabric(
        properties.get(property)?,
        properties.get("practice.resin_ratio")?,
    ))
}

fn shell_surface(properties: &Properties) -> Result<SurfaceConstruction, PropertyError> {
    Ok(SurfaceConstruction {
        spar: Some(carbon_spar(properties)?),
        spar_joints: properties.get("practice.spar_joints")?,
        ribs: None,
        foam_core: Some(properties.get("foam.density")?),
        stressed_skin: Some(StressedSkin {
            name: "skin",
            laminate: Solid::named("carbon_laminate", properties)?,
            core: Layup::default(),
            coverage: 1.0,
            stock_thickness: properties.get("practice.shell_skin")?,
        }),
        skins: vec![],
        strips: vec![Strip {
            name: "hinge closeouts",
            linear_mass: 2.0
                * properties.get("practice.edge_stick_area")?
                * properties.get("spruce.density")?,
        }],
    })
}

fn wood_spar(properties: &Properties) -> Result<Spar, PropertyError> {
    Ok(Spar {
        caps: Solid::named("spruce", properties)?,
        minimum_cap_area: properties.get("practice.wood_cap_area")?,
        depth_ratio: 0.85,
        web_laminate: Solid {
            strength: properties.get("balsa.shear_strength")?,
            ..Solid::named("balsa", properties)?
        },
        minimum_web_thickness: properties.get("practice.wood_web_thickness")?,
    })
}

fn carbon_spar(properties: &Properties) -> Result<Spar, PropertyError> {
    Ok(Spar {
        caps: Solid::named("carbon_caps", properties)?,
        minimum_cap_area: properties.get("practice.cap_area")?,
        depth_ratio: 0.85,
        web_laminate: Solid {
            strength: properties.get("carbon_laminate.shear_strength_45")?,
            ..Solid::named("carbon_laminate", properties)?
        },
        minimum_web_thickness: properties.get("practice.web_laminate")?,
    })
}
