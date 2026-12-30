//! How an airframe is built, part by part.
//!
//! The loads size the spars, the booms, the frame of a wood body, and the plates under the
//! mounts. Every other part uses a stock size that builders of small aircraft print on their
//! drawings, from `practice` in `data/materials.toml`. The parts then add up to the component.
//!
//! Stock sizes do not grow with the aircraft. The drawings are for takeoff masses
//! from about 1 kg to 17 kg, which is the range that this model covers.

use serde::Deserialize;

use crate::material::{Layup, Properties, PropertyError, Solid};
use crate::structure::section::wrinkling_stress;
use crate::structure::{
    Allowances, BodyConstruction, BoomConstruction, Construction, Core, CrossSection, Formers,
    Plate, PlateSize, Ribs, SizedSkin, Skin, SkinSupport, Spar, Strip, SurfaceConstruction, Truss,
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
    /// Thinnest and thickest skin, all layers together. The thinnest is an assumption, one
    /// layer of 90 g/m2 carbon for each face, or 1/16 in balsa.
    pub(crate) fn skin_range(self) -> (f64, f64) {
        let thinnest = match self {
            Self::WoodRibs => 0.0016,
            Self::CarbonSparRibs => 0.00024,
            Self::Shell => 0.00012,
        };
        (thinnest, 10.0 * thinnest)
    }

    /// From one skin that you can build to the next. One more layer of carbon, on both faces of
    /// a nose box, or a balsa sheet that is 1/32 in thicker.
    pub(crate) fn skin_step(self) -> f64 {
        let (thinnest, _) = self.skin_range();
        match self {
            Self::WoodRibs => 0.5 * thinnest,
            Self::CarbonSparRibs | Self::Shell => thinnest,
        }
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
                sized_skin: Some(SizedSkin {
                    name: SHEETING,
                    laminate: Solid::named("balsa", properties)?,
                    shear_modulus: properties.get("balsa.shear_modulus")?,
                    support: SkinSupport::RibsOnly,
                    coverage: properties.get("practice.wood_sheeting_coverage")?,
                    stock_thickness: properties.get("practice.wood_sheeting")?,
                }),
                skins: vec![film],
                strips: edges,
            },
            Self::CarbonSparRibs => SurfaceConstruction {
                spar: Some(Spar {
                    web_core: Some(balsa_core("practice.web_core", properties)?),
                    ..carbon_spar(properties)?
                }),
                spar_joints: properties.get("practice.spar_joints")?,
                ribs,
                foam_core: None,
                sized_skin: Some(SizedSkin {
                    name: "nose box",
                    laminate: Solid::named("carbon_laminate", properties)?,
                    shear_modulus: properties.get("carbon_laminate.shear_modulus")?,
                    support: SkinSupport::SandwichOnRibs {
                        core: balsa_core("practice.nose_box_core", properties)?,
                        spacing: properties.get("practice.rib_spacing")?,
                    },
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
                sized_skin: None,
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
        let mounts = PlateSize::Mounts {
            strength: properties.get("plywood.strength")?,
        };
        let plate = |name, thickness, size| {
            Ok::<_, PropertyError>(Plate {
                name,
                density: plywood,
                thickness: properties.get(thickness)?,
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
                    rear_wood: Solid::named("balsa", properties)?,
                    minimum_longeron_area: properties.get("practice.longeron_area")?,
                    minimum_web_area: properties.get("practice.truss_web_area")?,
                    bay: properties.get("practice.truss_bay")?,
                }),
                formers: None,
                plates: vec![
                    plate(
                        "firewall and bulkhead",
                        "practice.wood_body_plate",
                        PlateSize::Section(2.0),
                    )?,
                    plate("wing and gear mounts", "practice.wood_body_plate", mounts)?,
                    Plate {
                        name: "floor",
                        density: properties.get("balsa.density")?,
                        thickness: properties.get("practice.wood_floor")?,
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
                    "wing and gear mounts",
                    "practice.shell_body_plate",
                    mounts,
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

pub(crate) const SHEETING: &str = "sheeting";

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

/// A sheet of balsa whose thickness `property` names.
fn balsa_core(property: &str, properties: &Properties) -> Result<Core, PropertyError> {
    Ok(Core {
        density: properties.get("balsa.density")?,
        thickness: properties.get(property)?,
    })
}

fn shell_surface(properties: &Properties) -> Result<SurfaceConstruction, PropertyError> {
    let laminate = Solid::named("carbon_laminate", properties)?;
    let wrinkling_stress = wrinkling_stress(
        properties.get("foam.wrinkling_factor")?,
        laminate.modulus,
        properties.get("foam.modulus")?,
        properties.get("foam.shear_modulus")?,
    );
    let mut spar = carbon_spar(properties)?;
    // Shear presses the web together along one of its fibre directions, with foam on both
    // sides.
    spar.web_laminate.strength = spar.web_laminate.strength.min(wrinkling_stress);
    Ok(SurfaceConstruction {
        spar: Some(spar),
        spar_joints: properties.get("practice.spar_joints")?,
        ribs: None,
        foam_core: Some(properties.get("foam.density")?),
        sized_skin: Some(SizedSkin {
            name: "skin",
            laminate,
            shear_modulus: properties.get("carbon_laminate.shear_modulus")?,
            support: SkinSupport::Foam { wrinkling_stress },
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
        // With its grain upright, this web is sheared off before it buckles.
        web_laminate: Solid {
            strength: properties.get("balsa.shear_strength")?,
            ..Solid::named("balsa", properties)?
        },
        web_shear_modulus: properties.get("balsa.shear_modulus")?,
        web_core: None,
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
        web_shear_modulus: properties.get("carbon_laminate.shear_modulus_45")?,
        web_core: None,
        minimum_web_thickness: properties.get("practice.web_laminate")?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sizing_can_choose_the_skins_from_stock() {
        for wing in [
            WingStyle::WoodRibs,
            WingStyle::CarbonSparRibs,
            WingStyle::Shell,
        ] {
            let stock = wing.construction(&Properties::standard()).unwrap();
            let (thinnest, thickest) = wing.skin_range();
            assert!(
                (thinnest..=thickest).contains(&stock.stock_skin()),
                "{wing:?}"
            );
        }
    }

    /// 0.5 * (50 GPa * 12 MPa * 5 MPa)^(1/3) = 72.11 MPa, in place of 150 MPa.
    #[test]
    fn foam_lets_the_web_of_a_shell_wrinkle() {
        let wing = WingStyle::Shell
            .construction(&Properties::standard())
            .unwrap();
        let strength = wing.spar.unwrap().web_laminate.strength;
        assert!((strength / 72.11e6 - 1.0).abs() < 1e-3, "{strength}");
    }
}
