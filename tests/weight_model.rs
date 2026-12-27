//! Gradients and speed of the whole mass list.

use mainspar::Scalar;
use mainspar::design::{Battery, Body, Boom, Design, Motor, Power, Propeller, Surface, Tail, Wing};
use mainspar::loads::LoadRequirements;
use mainspar::mass::MassList;
use mainspar::material::{Layup, Properties, Solid};
use mainspar::structure::{
    Allowances, BodyConstruction, BodyStyle, BoomConstruction, Construction, Gauge, Pitch, Ribs,
    Skin, Spar, Style, SurfaceConstruction, TailStyle, TubeShape, WingStyle, mass_list,
};
use nalgebra::SVector;
use num_dual::gradient;

const VARIABLES: usize = 12;

const START: [f64; VARIABLES] = [
    3.0, 0.32, 0.22, 0.12, 1.1, 0.9, 0.18, 1.2, 0.15, 0.9, 0.04, 8.0,
];

fn design<T: Scalar>(x: &[T]) -> Design<T> {
    let tail = Surface {
        span: x[5],
        root_chord: x[6],
        tip_chord: x[6],
        thickness_ratio: T::from(0.09),
    };
    Design {
        wing: Wing {
            surface: Surface {
                span: x[0],
                root_chord: x[1],
                tip_chord: x[2],
                thickness_ratio: x[3],
            },
            x: T::from(0.5),
            camber: T::from(0.0),
            washout: T::from(0.0),
        },
        tail: Tail {
            surface: tail,
            dihedral: T::from(0.0),
            fin: Some(Surface {
                span: x[5] * 0.4,
                ..tail
            }),
            arm: x[4],
            height: T::from(0.0),
        },
        body: Body {
            length: x[7],
            width: x[8],
            height: x[8],
            boom: Some(Boom {
                count: 1,
                length: x[9],
                front_diameter: x[10],
                rear_diameter: x[10] * 0.6,
            }),
        },
        power: Power {
            motor: Motor {
                mass: T::from(0.0),
                torque_constant: T::from(0.0),
            },
            propeller: Propeller {
                diameter: T::from(0.0),
                pitch: T::from(0.0),
            },
            battery: Battery {
                mass: T::from(0.0),
                voltage: T::from(0.0),
            },
        },
    }
}

fn caps_and_web(properties: &Properties) -> Spar {
    let mut web = Solid::named("carbon_laminate", properties).unwrap();
    web.strength = properties.get("carbon_laminate.shear_strength_45").unwrap();
    Spar::CapsAndWeb {
        caps: Solid::named("carbon_caps", properties).unwrap(),
        cap_area: Gauge::Sized { minimum: 2e-6 },
        depth_ratio: 0.85,
        web_core: Layup::sheet(52.0, 0.005),
        web_laminate: web,
        web_thickness: Gauge::Sized { minimum: 0.2e-3 },
        web_reach: 0.83,
    }
}

fn tube(properties: &Properties) -> Spar {
    Spar::Tubes {
        count: 1.0,
        shape: TubeShape::Round,
        outer: 0.030,
        wall: Gauge::Sized { minimum: 0.3e-3 },
        reach: 0.8,
        material: Solid::named("wrapped_carbon", properties).unwrap(),
    }
}

fn construction(properties: &Properties, wing_spar: Spar) -> Construction {
    let surface = |spar| SurfaceConstruction {
        spar: Some(spar),
        spar_joints: 0.1,
        cores: vec![],
        ribs: Some(Ribs {
            pitch: Pitch::Every(0.15),
            layup: Layup::sheet(140.0, 0.002),
            solid_fraction: 0.6,
        }),
        skins: vec![Skin {
            name: "covering",
            layup: Layup { areal_mass: 0.2 },
            coverage: 1.0,
        }],
        strips: vec![],
    };
    // Has every kind of body part except frames.
    let body: BodyConstruction = Style {
        wing: WingStyle::WoodRibs,
        tail: TailStyle::Film,
        body: BodyStyle::WoodFrame,
        landing_gear: true,
    }
    .construction(properties)
    .unwrap()
    .body;
    Construction {
        wing: surface(wing_spar),
        tail: surface(caps_and_web(properties)),
        body,
        boom: Some(BoomConstruction {
            laminate: Solid::named("carbon_laminate", properties).unwrap(),
            wall: Gauge::Sized { minimum: 0.1e-3 },
            core: Layup::default(),
        }),
        allowances: Allowances {
            glue: 0.06,
            landing_gear: 0.05,
            as_built: 1.1,
        },
    }
}

fn requirements(
    airspeed: f64,
    gust_speed: f64,
    max_tip_deflection: Option<f64>,
) -> LoadRequirements {
    LoadRequirements {
        manoeuvre_factor: 4.0,
        airspeed,
        air_density: 1.2,
        gust_speed,
        safety_factor: 1.5,
        landing_factor: 4.0,
        wing_max_lift: 1.3,
        tail_max_lift: 0.8,
        max_tip_deflection,
    }
}

fn evaluate<T: Scalar>(
    x: &[T],
    construction: &Construction,
    requirements: &LoadRequirements,
) -> MassList<T> {
    let requirements = requirements.at_airspeed(T::from(requirements.airspeed));
    mass_list(&design(x), construction, &requirements, x[11], &[]).unwrap()
}

fn assert_gradient_matches(construction: &Construction, requirements: &LoadRequirements) {
    // Mass and centre of gravity, so that positions are checked too.
    let moment = |list: MassList<f64>| list.total() * list.centre_of_gravity().unwrap()[0];
    let (_, exact) = gradient(
        |x: SVector<_, VARIABLES>| {
            let list = evaluate(x.as_slice(), construction, requirements);
            list.total() * list.centre_of_gravity().unwrap()[0]
        },
        &SVector::from(START),
    );
    for i in 0..VARIABLES {
        let step = START[i] * 1e-4;
        let at = |offset: f64| {
            let mut x = START;
            x[i] += offset * step;
            moment(evaluate(&x, construction, requirements))
        };
        // Fourth-order central difference.
        let numerical = (8.0 * (at(1.0) - at(-1.0)) - (at(2.0) - at(-2.0))) / (12.0 * step);
        let error = (exact[i] - numerical).abs() / numerical.abs().max(1e-6);
        assert!(
            error < 1e-6,
            "variable {i}: {} is not {numerical}",
            exact[i]
        );
    }
}

#[test]
fn gradients_match_numerical_differences() {
    let properties = Properties::standard();
    for spar in [caps_and_web(&properties), tube(&properties)] {
        let construction = construction(&properties, spar);
        for requirements in [
            requirements(25.0, 0.0, None),
            requirements(25.0, 0.0, Some(0.02)),
            requirements(25.0, 6.0, None),
            requirements(14.0, 15.0, None),
        ] {
            assert_gradient_matches(&construction, &requirements);
        }
    }
}

/// Run with `cargo test --release --test weight_model -- --ignored --nocapture`.
#[test]
#[ignore = "timing needs a release build and an idle machine"]
fn mass_list_with_gradients_takes_under_a_millisecond() {
    let properties = Properties::standard();
    let construction = construction(&properties, caps_and_web(&properties));
    let requirements = requirements(25.0, 0.0, Some(0.02));
    let x = SVector::from(START);
    let mut times: Vec<f64> = (0..2000)
        .map(|_| {
            let start = std::time::Instant::now();
            let (mass, slopes) = gradient(
                |x: SVector<_, VARIABLES>| {
                    evaluate(x.as_slice(), &construction, &requirements).total()
                },
                std::hint::black_box(&x),
            );
            std::hint::black_box((mass, slopes));
            start.elapsed().as_secs_f64()
        })
        .collect();
    times.sort_by(f64::total_cmp);
    let (median, slowest) = (times[1000], times[1980]);
    println!(
        "median {:.1} us, 99th percentile {:.1} us",
        median * 1e6,
        slowest * 1e6
    );
    assert!(slowest < 1e-3);
}
