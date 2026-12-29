//! Checks the mass list on many designs, from 0.5 kg to 150 kg.
//!
//! These checks hold for any correct weight model, so they need no measured weights.

use mainspar::Scalar;
use mainspar::aero::Airfoil;
use mainspar::design::{Battery, Body, Boom, Design, Motor, Power, Propeller, Surface, Tail, Wing};
use mainspar::loads::{LoadRequirements, WingStiffness};
use mainspar::mass::MassList;
use mainspar::material::{Estimate, Properties, PropertyError};
use mainspar::structure::{
    BodyStyle, Construction, SkinSupport, Style, TailStyle, WingStyle, mass_list, mass_range,
};
use nalgebra::SVector;
use num_dual::gradient;

const DESIGNS: usize = 1000;

/// Takeoff mass, wing span, wing chord, wing thickness ratio, tail arm, tail span,
/// tail chord, body length, body width, boom diameter, and wing skin thickness.
const VARIABLES: usize = 11;
type Point = [f64; VARIABLES];

#[derive(Debug, Clone, Copy)]
struct Sample {
    point: Point,
    taper: f64,
    vee_tail: bool,
    has_boom: bool,
    load_factor: f64,
}

/// Point `index` of the Halton sequence, which fills the range evenly.
fn halton(mut index: usize, base: usize) -> f64 {
    let (mut value, mut digit) = (0.0, 1.0);
    while index > 0 {
        digit /= base as f64;
        value += digit * (index % base) as f64;
        index /= base;
    }
    value
}

fn samples() -> impl Iterator<Item = Sample> {
    (1..=DESIGNS).map(|index| {
        let mut bases = [2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31].into_iter();
        let mut between = |low: f64, high: f64| {
            low + (high - low) * halton(index, bases.next().expect("one base for each choice"))
        };
        let mass = 10_f64.powf(between(0.5_f64.log10(), 150_f64.log10()));
        // Wing loading in kg/m2 grows with the cube root of mass.
        let area = mass.powf(2.0 / 3.0) / between(2.0, 8.0);
        let span = (area * between(5.0, 22.0)).sqrt();
        let chord = area / span;
        let thickness_ratio = between(0.09, 0.18);
        let arm = chord * between(2.5, 5.0);
        let tail_area = area * between(0.10, 0.25);
        let tail_span = (tail_area * 4.0).sqrt();
        let width = 0.08 * mass.cbrt() * between(0.7, 1.3);
        Sample {
            point: [
                mass,
                span,
                chord,
                thickness_ratio,
                arm,
                tail_span,
                tail_area / tail_span,
                width * between(4.0, 9.0),
                width,
                width * 0.4,
                between(0.0001, 0.001),
            ],
            taper: between(0.4, 1.0),
            vee_tail: index % 3 == 0,
            has_boom: index % 2 == 0,
            load_factor: between(2.5, 6.0),
        }
    })
}

fn design<T: Scalar>(x: &[T], sample: &Sample) -> Design<T> {
    let root_chord = x[2] * 2.0 / (1.0 + sample.taper);
    let tail = Surface {
        span: x[5],
        root_chord: x[6],
        tip_chord: x[6],
        thickness_ratio: T::from(0.10),
    };
    let zero = T::from(0.0);
    Design {
        wing: Wing {
            surface: Surface {
                span: x[1],
                root_chord,
                tip_chord: root_chord * sample.taper,
                thickness_ratio: x[3],
            },
            airfoil: Airfoil::generic(),
            x: x[7] * 0.4,
            camber: zero,
            washout: zero,
            skin: x[10],
        },
        tail: Tail {
            surface: tail,
            dihedral: zero,
            fin: (!sample.vee_tail).then(|| Surface {
                span: x[5] * 0.4,
                ..tail
            }),
            arm: x[4],
            height: zero,
        },
        body: Body {
            length: x[7],
            width: x[8],
            height: x[8] * 1.2,
            boom: sample.has_boom.then(|| Boom {
                count: 1,
                length: x[4],
                front_diameter: x[9],
                rear_diameter: x[9] * 0.6,
            }),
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

const WINGS: [WingStyle; 3] = [
    WingStyle::WoodRibs,
    WingStyle::CarbonSparRibs,
    WingStyle::Shell,
];

fn construction(wing: WingStyle, properties: &Properties) -> Construction {
    let (tail, body) = match wing {
        WingStyle::WoodRibs => (TailStyle::Film, BodyStyle::WoodFrame),
        WingStyle::CarbonSparRibs => (TailStyle::Film, BodyStyle::Shell),
        WingStyle::Shell => (TailStyle::Shell, BodyStyle::Shell),
    };
    let style = Style {
        wing,
        tail,
        body,
        landing_gear: true,
    };
    style.construction(properties).unwrap()
}

/// The standard properties with thinnest gauges of zero.
fn without_thinnest_gauges() -> Properties {
    let mut properties = Properties::standard();
    let zero = Estimate {
        value: 0.0,
        low: 0.0,
        high: 0.0,
    };
    for name in [
        "practice.wood_cap_area",
        "practice.wood_web_thickness",
        "practice.cap_area",
        "practice.web_laminate",
        "practice.wrapped_tube_wall",
    ] {
        properties.get(name).unwrap();
        properties.insert(name.to_owned(), zero).unwrap();
    }
    properties
}

fn requirements<T: Scalar>(manoeuvre_factor: f64) -> LoadRequirements<T> {
    LoadRequirements {
        manoeuvre_factor,
        // Fast enough that stall never caps the load factor.
        airspeed: T::from(100.0),
        air_density: 1.225,
        gust_speed: 0.0,
        safety_factor: 1.5,
        landing_factor: 4.0,
        wing_max_lift: 1.4,
        tail_max_lift: 0.8,
        max_tip_deflection: None,
        wing_stiffness: WingStiffness::calculated(),
    }
}

fn weigh<T: Scalar>(
    x: &[T],
    sample: &Sample,
    construction: &Construction,
    load_factor: f64,
) -> MassList<T> {
    mass_list(
        &design(x, sample),
        construction,
        &requirements(load_factor),
        x[0],
        &[],
    )
}

fn for_each_design(check: impl Fn(&Sample, &Construction, MassList<f64>)) {
    let properties = Properties::standard();
    for construction in WINGS.map(|wing| construction(wing, &properties)) {
        for sample in samples() {
            let list = weigh(&sample.point, &sample, &construction, sample.load_factor);
            check(&sample, &construction, list);
        }
    }
}

#[test]
fn every_line_is_a_mass_inside_the_aircraft() {
    for_each_design(|sample, _, list| {
        let design = design(&sample.point, sample);
        let last = design.wing.x + design.tail.arm + design.body.length;
        for item in &list.items {
            assert!(
                item.mass.is_finite() && item.mass > 0.0,
                "{item:?} for {sample:?}"
            );
            assert!(
                (0.0..=last).contains(&item.position[0]),
                "{item:?} for {sample:?}"
            );
        }
    });
}

#[test]
fn harder_loads_never_make_a_lighter_aircraft() {
    for_each_design(|sample, construction, list| {
        let total = list.total();
        let mut heavier = sample.point;
        heavier[0] *= 1.1;
        for (point, factor) in [
            (&sample.point, sample.load_factor * 1.1),
            (&heavier, sample.load_factor),
        ] {
            let loaded = weigh(point, sample, construction, factor);
            assert!(loaded.total() >= total, "{sample:?}");
        }
    });
}

/// The construction with ribs and sandwich cores for a wing `scale` times as large. The core of
/// the web has no mass, because no load sizes it.
fn with_scaled_cores(mut construction: Construction, scale: f64) -> Construction {
    if let Some(core) = construction
        .wing
        .spar
        .as_mut()
        .and_then(|spar| spar.web_core.as_mut())
    {
        core.density = 0.0;
        core.thickness *= scale;
    }
    if let Some(SkinSupport::SandwichOnRibs { core, spacing }) = construction
        .wing
        .sized_skin
        .as_mut()
        .map(|skin| &mut skin.support)
    {
        core.thickness *= scale;
        *spacing *= scale;
    }
    construction
}

/// Enlarging every dimension by `k` and the mass by `k^3` multiplies the root
/// moment by `k^4` and the cap force by `k^3`. Spar mass then grows as `k^4`.
#[test]
fn spars_sized_by_strength_follow_the_square_cube_law() {
    const K: f64 = 1.5;
    let properties = without_thinnest_gauges();
    for (wing, sample) in WINGS
        .into_iter()
        .flat_map(|wing| samples().map(move |s| (wing, s)))
    {
        let construction = construction(wing, &properties);
        let mut enlarged = sample;
        for (index, value) in enlarged.point.iter_mut().enumerate() {
            *value *= match index {
                0 => K.powi(3),
                3 => 1.0,
                // Stress grows with size, and a skin that carries the same share must too.
                10 => K.powi(2),
                _ => K,
            };
        }
        let spar = |sample: &Sample, scale: f64| {
            let construction = with_scaled_cores(construction.clone(), scale);
            let list = weigh(&sample.point, sample, &construction, sample.load_factor);
            let spar = list.items.iter().find(|item| item.name.0 == "wing spar");
            spar.unwrap().mass
        };
        let growth = spar(&enlarged, K) / spar(&sample, 1.0);
        assert!(
            (growth / K.powi(4) - 1.0).abs() < 1e-9,
            "{growth} for {sample:?}"
        );
    }
}

/// Airspeed, gust speed, and tip deflection limit. Together with the loads above, they
/// reach gusts, stall, and spars that the deflection sizes.
const LOAD_CASES: [(f64, f64, Option<f64>); 4] = [
    (100.0, 0.0, None),
    (25.0, 0.0, Some(0.02)),
    (25.0, 6.0, None),
    (14.0, 15.0, None),
];

/// The total mass, or its moment about the nose, which also depends on the positions.
fn measure<T: Scalar>(list: &MassList<T>, moment: bool) -> T {
    if moment {
        list.items
            .iter()
            .map(|item| item.mass * item.position[0])
            .sum()
    } else {
        list.total()
    }
}

fn assert_gradient_matches(
    sample: &Sample,
    construction: &Construction,
    (airspeed, gust_speed, max_tip_deflection): (f64, f64, Option<f64>),
    moment: bool,
) {
    fn weigh_at<T: Scalar>(
        x: &[T],
        sample: &Sample,
        construction: &Construction,
        (airspeed, gust_speed, max_tip_deflection): (f64, f64, Option<f64>),
    ) -> MassList<T> {
        let requirements = LoadRequirements {
            airspeed: T::from(airspeed),
            gust_speed,
            max_tip_deflection,
            ..requirements(sample.load_factor)
        };
        mass_list(&design(x, sample), construction, &requirements, x[0], &[])
    }
    let case = (airspeed, gust_speed, max_tip_deflection);
    let value = |x: &Point| measure(&weigh_at(x, sample, construction, case), moment);
    let (dual_value, exact) = gradient(
        |x: SVector<_, VARIABLES>| {
            measure(&weigh_at(x.as_slice(), sample, construction, case), moment)
        },
        &SVector::from(sample.point),
    );
    let nominal = value(&sample.point);
    assert!((dual_value / nominal - 1.0).abs() < 1e-12);
    for index in 0..VARIABLES {
        let step = sample.point[index] * 1e-5;
        let at = |offset: f64| {
            let mut x = sample.point;
            x[index] += offset * step;
            value(&x)
        };
        let (forward, backward) = ((at(1.0) - nominal) / step, (nominal - at(-1.0)) / step);
        // The slope jumps where a load takes over from a thinnest gauge.
        let (low, high) = (forward.min(backward), forward.max(backward));
        let slack = 1e-5 * (nominal / sample.point[index] + exact[index].abs());
        assert!(
            (low - slack..=high + slack).contains(&exact[index]),
            "variable {index}: {} is not in {low} to {high} for {sample:?} in {case:?}",
            exact[index]
        );
    }
}

#[test]
fn gradients_match_numerical_differences() {
    let properties = Properties::standard();
    for construction in WINGS.map(|wing| construction(wing, &properties)) {
        for sample in samples() {
            for case in LOAD_CASES {
                for moment in [false, true] {
                    assert_gradient_matches(&sample, &construction, case, moment);
                }
            }
        }
    }
}

/// The search for the takeoff mass settles only if each extra kilogram carried
/// adds less than a kilogram of airframe.
#[test]
fn an_extra_kilogram_adds_less_than_a_kilogram_of_airframe() {
    for_each_design(|sample, construction, list| {
        let mut heavier = sample.point;
        heavier[0] *= 1.01;
        let added = weigh(&heavier, sample, construction, sample.load_factor).total();
        let growth = (added - list.total()) / (heavier[0] - sample.point[0]);
        assert!((0.0..1.0).contains(&growth), "{growth} for {sample:?}");
    });
}

#[test]
fn ranges_hold_the_best_estimate() {
    let properties = Properties::standard();
    for wing in WINGS {
        for sample in samples().step_by(10) {
            let weigh = |properties: &Properties| {
                let construction = construction(wing, properties);
                Ok::<_, PropertyError>(weigh(
                    &sample.point,
                    &sample,
                    &construction,
                    sample.load_factor,
                ))
            };
            let (_, total) = mass_range(&properties, weigh).unwrap();
            assert!(
                0.0 < total.low && total.low < total.value && total.value < total.high,
                "{total:?} for {sample:?}"
            );
        }
    }
}
