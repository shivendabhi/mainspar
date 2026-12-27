//! Known masses inside a design loop, where the takeoff mass follows the parts.

use mainspar::Scalar;
use mainspar::design::{Battery, Body, Design, Motor, Power, Propeller, Surface, Tail, Wing};
use mainspar::loads::LoadRequirements;
use mainspar::mass::{Basis, MassItem, MassList, SourceId};
use mainspar::material::{Properties, PropertyError};
use mainspar::structure::{BodyStyle, Style, TailStyle, WingStyle, mass_list, mass_range};
use mainspar::updates::{KnownMass, MassUpdates};
use num_dual::first_derivative;

fn design<T: Scalar>(span: T) -> Design<T> {
    let number = T::from;
    let zero = number(0.0);
    let surface = |span, chord, thickness_ratio| Surface {
        span,
        root_chord: number(chord),
        tip_chord: number(chord),
        thickness_ratio: number(thickness_ratio),
    };
    Design {
        wing: Wing {
            surface: surface(span, 0.25, 0.12),
            x: number(0.4),
            camber: zero,
            washout: zero,
        },
        tail: Tail {
            surface: surface(number(0.7), 0.17, 0.09),
            dihedral: zero,
            fin: Some(surface(number(0.28), 0.17, 0.09)),
            arm: number(0.8),
            height: zero,
        },
        body: Body {
            length: number(1.2),
            width: number(0.12),
            height: number(0.12),
            boom: None,
        },
        power: Power {
            motor: Motor {
                mass: zero,
                torque_constant: zero,
            },
            propeller: Propeller {
                diameter: zero,
                pitch: zero,
            },
            battery: Battery {
                mass: zero,
                voltage: zero,
            },
        },
    }
}

/// The updated list at the takeoff mass that it adds up to.
fn settle<T: Scalar>(span: T, properties: &Properties, updates: &MassUpdates) -> MassList<T> {
    let construction = Style {
        wing: WingStyle::WoodRibs,
        tail: TailStyle::Film,
        body: BodyStyle::WoodFrame,
        landing_gear: true,
    }
    .construction(properties)
    .unwrap();
    let requirements = LoadRequirements {
        manoeuvre_factor: 4.0,
        airspeed: 100.0,
        air_density: 1.225,
        gust_speed: 0.0,
        safety_factor: 1.5,
        landing_factor: 4.0,
        wing_max_lift: 1.4,
        tail_max_lift: 0.8,
        max_tip_deflection: None,
    }
    .at_airspeed(T::from(100.0));
    let payload = MassItem {
        name: "payload".into(),
        mass: T::from(1.5),
        position: [T::from(0.4), T::from(0.0), T::from(0.0)],
        basis: Basis::Calculated,
    };
    let mut takeoff_mass = T::from(3.0);
    for _ in 0..100 {
        let list = mass_list(
            &design(span),
            &construction,
            &requirements,
            takeoff_mass,
            std::slice::from_ref(&payload),
        )
        .unwrap();
        let list = updates.apply(list);
        let settled = (list.total() - takeoff_mass).re().abs() < 1e-13;
        takeoff_mass = list.total();
        if settled {
            return list;
        }
    }
    panic!("the takeoff mass did not settle");
}

fn component(list: &MassList<f64>, name: &str) -> f64 {
    let lines = list
        .items
        .iter()
        .filter(|item| item.name.0.starts_with(name));
    lines.map(|item| item.mass).sum()
}

/// The wing of the 2.5 m design, weighed at `ratio` times its calculated mass.
fn weighed_wing(properties: &Properties, ratio: f64) -> MassUpdates {
    let calculated = settle(2.5, properties, &MassUpdates::default());
    let nominal = settle(2.5, &Properties::standard(), &MassUpdates::default());
    let known = KnownMass {
        part: "wing".to_owned(),
        mass: component(&nominal, "wing") * ratio,
        source: SourceId("scale".to_owned()),
    };
    MassUpdates::new(&calculated, vec![known]).unwrap()
}

#[test]
fn a_heavier_wing_makes_the_rest_of_the_aircraft_heavier() {
    let properties = Properties::standard();
    let before = settle(2.5, &properties, &MassUpdates::default());
    let after = settle(2.5, &properties, &weighed_wing(&properties, 1.3));
    let wing_growth = component(&after, "wing") - component(&before, "wing");
    assert!(wing_growth > 0.0);
    assert!(after.total() - before.total() > wing_growth);
    assert!(component(&after, "landing gear") > component(&before, "landing gear"));
}

#[test]
fn a_weighed_wing_still_grows_with_the_span() {
    let properties = Properties::standard();
    let updates = weighed_wing(&properties, 1.3);
    let growth = |updates: &MassUpdates| {
        let at = |span| component(&settle(span, &properties, updates), "wing");
        at(3.0) / at(2.5)
    };
    let (calculated, updated) = (growth(&MassUpdates::default()), growth(&updates));
    assert!(updated > 1.1, "{updated}");
    // They differ only because the heavier aircraft loads its spar more.
    assert!((updated / calculated - 1.0).abs() < 0.01);
}

#[test]
fn a_weighed_wing_narrows_the_range() {
    let range = |weighed: bool| {
        mass_range(&Properties::standard(), |properties| {
            let updates = if weighed {
                weighed_wing(properties, 1.0)
            } else {
                MassUpdates::default()
            };
            Ok::<_, PropertyError>(settle(2.5, properties, &updates))
        })
        .unwrap()
    };
    let ((_, before), (list, after)) = (range(false), range(true));
    assert!((before.value - after.value).abs() < 1e-9);
    assert!(after.high - after.low < 0.9 * (before.high - before.low));
    let wing = list
        .items
        .iter()
        .find(|item| item.name.0 == "wing")
        .unwrap();
    assert_eq!(wing.basis, Basis::Sourced(SourceId("scale".to_owned())));
}

#[test]
fn gradients_pass_through_an_update() {
    let properties = Properties::standard();
    let updates = weighed_wing(&properties, 1.3);
    let (_, exact) = first_derivative(|span| settle(span, &properties, &updates).total(), 2.5);
    let at = |span: f64| settle(span, &properties, &updates).total();
    let numerical = (at(2.5 + 1e-4) - at(2.5 - 1e-4)) / 2e-4;
    assert!(
        (exact / numerical - 1.0).abs() < 1e-6,
        "{exact} {numerical}"
    );
}
