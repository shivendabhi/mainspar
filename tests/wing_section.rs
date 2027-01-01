//! Checks the surface model against a wing section whose parts were weighed.
//!
//! Source: J. Ramos, "Structural design of a wing for a UAV", Técnico Lisboa,
//! 2015, sections 7 and 8, figure 14, and table 10. The section is a half-scale
//! model of the first metre of the wing.

use std::f64::consts::PI;

use mainspar::aero::Airfoil;
use mainspar::design::Surface;
use mainspar::mass::MassList;
use mainspar::material::{Estimate, Layup, Properties, PropertyError};
use mainspar::structure::{
    Ribs, Skin, Strip, SurfaceConstruction, SurfaceLoads, mass_range, surface_items,
};

const MEASURED: f64 = 41.37e-3;

const GLASS_THICKNESS: f64 = 0.10e-3;
const BALSA_THICKNESS: f64 = 1.5e-3;
const CHORD: f64 = 0.175;

/// Numbers that the paper does not state.
fn properties() -> Properties {
    let mut properties = Properties::standard();
    let mut assume = |name: &str, value, low, high| {
        let estimate = Estimate { value, low, high };
        properties.insert(name.to_owned(), estimate).unwrap();
    };
    assume("section.thickness_ratio", 0.12, 0.09, 0.15);
    // Scaled from figure 14, where two lines could be the edge of the cover.
    assume("section.leading_cover_width", 0.027, 0.022, 0.032);
    assume("section.trailing_cover_width", 0.0146, 0.012, 0.017);
    assume("section.glass_density", 1900.0, 1700.0, 2000.0);
    properties
}

fn wing_section(properties: &Properties) -> Result<MassList<f64>, PropertyError> {
    let balsa = properties.get("balsa.density")?;
    let glass = properties.get("section.glass_density")?;
    let surface = Surface {
        span: 0.5,
        root_chord: CHORD,
        tip_chord: CHORD,
        thickness_ratio: properties.get("section.thickness_ratio")?,
    };
    let rib_area = 0.685 * surface.thickness_ratio * CHORD * CHORD;
    let hole_area = PI * 0.005_f64.powi(2);
    let strip = |name, density, section_area| Strip {
        name,
        linear_mass: density * section_area,
    };
    let construction = SurfaceConstruction {
        spar: None,
        spar_joints: 0.0,
        foam_core: None,
        sized_skin: None,
        ribs: Some(Ribs {
            // Six ribs.
            spacing: 0.1,
            layup: Layup::sheet(balsa, BALSA_THICKNESS)
                + Layup::sheet(glass, 2.0 * GLASS_THICKNESS),
            solid_fraction: 1.0 - hole_area / rib_area,
        }),
        skins: vec![Skin {
            name: "film",
            layup: Layup {
                areal_mass: properties.get("film.oracover_areal_mass")?,
            },
            coverage: 1.0,
        }],
        strips: vec![
            strip("spar", balsa, 0.003 * 0.010),
            strip("spar glass", glass, 2.0 * GLASS_THICKNESS * 0.010),
            strip(
                "carbon tube",
                properties.get("pultruded_carbon.density")?,
                PI / 4.0 * (0.004_f64.powi(2) - 0.003_f64.powi(2)),
            ),
            strip(
                "leading edge covers",
                balsa,
                2.0 * BALSA_THICKNESS * properties.get("section.leading_cover_width")?,
            ),
            strip(
                "trailing edge covers",
                balsa,
                2.0 * BALSA_THICKNESS * properties.get("section.trailing_cover_width")?,
            ),
        ],
    };
    let unloaded = SurfaceLoads {
        limit: 0.0,
        safety_factor: 1.0,
        max_tip_deflection: None,
        bending_stiffness: 1.0,
        strength: 1.0,
    };
    let mut items = surface_items(
        "section",
        &surface,
        &Airfoil::generic(),
        &construction,
        None,
        unloaded,
        [0.0; 3],
    );
    let parts: f64 = items.iter().map(|item| item.mass).sum();
    items.push(mainspar::mass::MassItem {
        name: "glue".into(),
        mass: parts * properties.get("allowance.glue")?,
        ..items[0].clone()
    });
    Ok(MassList { items })
}

#[test]
fn predicts_the_weighed_section() {
    let (list, total) = mass_range(&properties(), wing_section).unwrap();
    for item in &list.items {
        println!("{:32} {:6.2} g", item.name.0, item.mass * 1e3);
    }
    println!(
        "total {:.2} g, from {:.2} to {:.2}",
        total.value * 1e3,
        total.low * 1e3,
        total.high * 1e3
    );
    let error = total.value / MEASURED - 1.0;
    assert!(error.abs() < 0.10, "error {:.1}%", error * 100.0);
    assert!(total.low < MEASURED && MEASURED < total.high);
}
