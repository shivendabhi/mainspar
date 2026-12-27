//! Checks the aerodynamic model on one small aircraft.

use std::time::Instant;

use mainspar::Scalar;
use mainspar::aero::{Aerodynamics, Air, Airfoil, Flap, Flight, Forces, Grid};
use mainspar::design::{
    Battery, Body, Boom, Design, Lift, Motor, Power, Propeller, Surface, Tail, Wing,
};
use nalgebra::SVector;
use num_dual::gradient;

const AIR: Air = Air {
    density: 1.225,
    viscosity: 1.81e-5,
};
const VARIABLES: usize = 15;

/// Span, root chord, tip chord, thickness ratio, wing position, camber, washout,
/// tail arm, tail span, tail chord, body length, body width, airspeed, angle of
/// attack, and tail angle.
const POINT: [f64; VARIABLES] = [
    2.6, 0.30, 0.20, 0.13, 0.45, 0.03, 0.02, 0.95, 0.65, 0.17, 1.1, 0.15, 25.0, 0.04, -0.03,
];

fn aircraft<T: Scalar>(x: &[T]) -> (Design<T>, Flight<T>) {
    let zero = T::from(0.0);
    let tail = Surface {
        span: x[8],
        root_chord: x[9],
        tip_chord: x[9] * 0.8,
        thickness_ratio: T::from(0.10),
    };
    let design = Design {
        wing: Wing {
            surface: Surface {
                span: x[0],
                root_chord: x[1],
                tip_chord: x[2],
                thickness_ratio: x[3],
            },
            x: x[4],
            camber: x[5],
            washout: x[6],
        },
        tail: Tail {
            surface: tail,
            dihedral: zero,
            fin: Some(Surface {
                span: x[8] * 0.45,
                ..tail
            }),
            arm: x[7],
            height: T::from(0.08),
        },
        body: Body {
            length: x[10],
            width: x[11],
            height: x[11],
            boom: Some(Boom {
                count: 1,
                length: x[7],
                front_diameter: T::from(0.03),
                rear_diameter: T::from(0.02),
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
    };
    let flight = Flight {
        air: AIR,
        airspeed: x[12],
        angle: x[13],
        tail_angle: x[14],
    };
    (design, flight)
}

/// The same aircraft with a V tail. Its dihedral changes with the width of the body, only
/// to give it a gradient.
fn vee_aircraft<T: Scalar>(x: &[T]) -> (Design<T>, Flight<T>) {
    let (mut design, flight) = aircraft(x);
    design.tail.fin = None;
    design.tail.dihedral = x[11] * 4.0;
    (design, flight)
}

/// Compares gradients with central differences.
#[track_caller]
fn assert_gradient(
    name: &str,
    value: impl Fn(&[f64; VARIABLES]) -> f64,
    exact: &SVector<f64, VARIABLES>,
) {
    let scale = value(&POINT).abs();
    for (index, x) in POINT.iter().enumerate() {
        let step = 1e-4 * x.abs();
        let moved = |by: f64| {
            let mut point = POINT;
            point[index] += by;
            value(&point)
        };
        let slope = (8.0 * (moved(step) - moved(-step)) - moved(2.0 * step) + moved(-2.0 * step))
            / (12.0 * step);
        // Compare the relative change of the result for a relative change of the input.
        let error = (slope - exact[index]).abs() * x.abs() / scale;
        assert!(
            error < 1e-5,
            "{name}, variable {index}: {} is not {slope}",
            exact[index]
        );
    }
}

fn point() -> SVector<f64, VARIABLES> {
    SVector::from(POINT)
}

fn moment_about_middle<T: Scalar>(forces: Forces<T>) -> T {
    forces.moment_about(T::from(0.5))
}

#[test]
fn force_gradients_match_a_numerical_check() {
    let model = Aerodynamics::new(Grid::COARSE).unwrap();
    macro_rules! check {
        ($name:literal, $pick:expr) => {
            check!($name, aircraft, $pick)
        };
        ($name:literal, $aircraft:ident, $pick:expr) => {{
            let (_, exact) = gradient(
                |x: SVector<_, VARIABLES>| {
                    let (design, flight) = $aircraft(x.as_slice());
                    let forces = model.forces(&design, &flight).unwrap();
                    $pick(forces)
                },
                &point(),
            );
            let value = |x: &[f64; VARIABLES]| {
                let (design, flight) = $aircraft(x);
                $pick(model.forces(&design, &flight).unwrap())
            };
            assert_gradient($name, value, &exact);
        }};
    }
    check!("lift", |f: Forces<_>| f.lift);
    check!("induced drag", |f: Forces<_>| f.induced_drag);
    check!("surface drag", |f: Forces<_>| f.surface_drag);
    check!("body drag", |f: Forces<_>| f.body_drag);
    check!("fittings drag", |f: Forces<_>| f.fittings_drag);
    check!("moment", moment_about_middle);
    check!("V tail lift", vee_aircraft, |f: Forces<_>| f.lift);
    check!("V tail drag", vee_aircraft, |f: Forces<_>| f.surface_drag);
    check!("V tail moment", vee_aircraft, moment_about_middle);
}

#[test]
fn a_v_tail_shows_the_air_its_whole_panels() {
    let tail_drag = |dihedral: f64| {
        let model = Aerodynamics::new(Grid::COARSE).unwrap();
        let (mut design, flight) = vee_aircraft(&POINT);
        // A small wing far away leaves the tail with most of the drag.
        design.wing.surface.root_chord = 0.05;
        design.wing.surface.tip_chord = 0.05;
        design.tail.dihedral = dihedral;
        model.forces(&design, &flight).unwrap().surface_drag
    };
    let (flat, leaning) = (tail_drag(0.0), tail_drag(0.7));
    println!("{flat:.4} N flat, {leaning:.4} N leaning");
    assert!((leaning / flat - 1.0).abs() < 0.04);
}

#[test]
fn a_v_tail_stands_for_smaller_level_tails() {
    let mut tail = aircraft(&POINT).0.tail;
    tail.surface = Surface {
        span: 2.0,
        root_chord: 0.5,
        tip_chord: 0.5,
        thickness_ratio: 0.1,
    };
    tail.dihedral = 60_f64.to_radians();
    assert!((tail.lifting_area() - 0.5).abs() < 1e-12);
    assert!((tail.level_area() - 0.25).abs() < 1e-12);
}

/// Purser and Campbell, NACA Report 823 (1945). The lift slope of a V tail is that of its
/// panels laid flat, times the square of the cosine of the dihedral. The panels also act on
/// each other, which this leaves out.
#[test]
fn a_leaning_tail_loses_lift_as_the_square_of_the_cosine() {
    let model = Aerodynamics::new(Grid::COARSE).unwrap();
    let lift_slope = |dihedral: f64| {
        let (mut design, flight) = vee_aircraft(&POINT);
        design.tail.dihedral = dihedral;
        let [low, high] = [-0.03, -0.01].map(|tail_angle| {
            let flight = Flight {
                tail_angle,
                ..flight
            };
            model.forces(&design, &flight).unwrap().lift
        });
        high - low
    };
    let share = lift_slope(0.7) / lift_slope(0.0);
    let expected = 0.7_f64.cos().powi(2);
    println!("{share:.4}, expected {expected:.4}");
    assert!((share / expected - 1.0).abs() < 0.05);
}

#[test]
fn neutral_point_gradients_match_a_numerical_check() {
    let model = Aerodynamics::new(Grid::COARSE).unwrap();
    let (value, exact) = gradient(
        |x: SVector<_, VARIABLES>| {
            let (design, flight) = aircraft(x.as_slice());
            model.neutral_point(&design, &flight).unwrap()
        },
        &point(),
    );
    println!("neutral point {value}");
    let numerical = |x: &[f64; VARIABLES]| {
        let (design, flight) = aircraft(x);
        model.neutral_point(&design, &flight).unwrap()
    };
    assert_gradient("neutral point", numerical, &exact);
}

#[test]
fn stall_gradients_match_a_numerical_check() {
    let model = Aerodynamics::new(Grid::COARSE).unwrap();
    for lift in [Lift::Plain, Lift::Flapped] {
        let (value, exact) = gradient(
            |x: SVector<_, VARIABLES>| {
                let (design, _) = aircraft(x.as_slice());
                model.stall(&design, lift, &AIR, 12.0, x[4]).unwrap().lift()
            },
            &point(),
        );
        println!("{lift:?} {value}");
        let numerical = |x: &[f64; VARIABLES]| {
            let (design, _) = aircraft(x);
            model.stall(&design, lift, &AIR, 12.0, x[4]).unwrap().lift()
        };
        assert_gradient("stall lift", numerical, &exact);
    }
}

/// Thin airfoil theory puts the angle without lift of this camber line at -1.04
/// degrees for each percent of camber (NACA 2412, -2.08 degrees). No strip of a wing
/// without twist has lift there, and the tail is turned into the flow.
#[test]
fn camber_shifts_the_lift_as_thin_airfoil_theory_says() {
    for grid in [Grid::COARSE, Grid::FINE] {
        let model = Aerodynamics::new(grid).unwrap();
        let lift_at = |angle: f64| {
            let mut x = POINT;
            (x[5], x[6], x[13], x[14]) = (0.02, 0.0, angle, -angle);
            let (design, flight) = aircraft(&x);
            model.forces(&design, &flight).unwrap().lift
        };
        let (low, high) = (lift_at(-0.05), lift_at(0.0));
        let zero_lift = (-0.05 - 0.05 * low / (high - low)).to_degrees();
        println!("no lift at {zero_lift:.3} degrees");
        assert!((zero_lift + 2.08).abs() < 0.05);
    }
}

/// The grids differ by little in lift and drag, for a wing with camber and twist.
#[test]
fn the_coarse_grid_agrees_with_the_fine_one() {
    let [coarse, fine] = [Grid::COARSE, Grid::FINE].map(|grid| {
        let (design, flight) = aircraft(&POINT);
        let model = Aerodynamics::new(grid).unwrap();
        let forces = model.forces(&design, &flight).unwrap();
        let flapped = model.stall(&design, Lift::Flapped, &AIR, 12.0, POINT[4]);
        [
            forces.lift,
            forces.induced_drag,
            flapped.unwrap().lift(),
            model.neutral_point(&design, &flight).unwrap(),
        ]
    });
    for (coarse, fine) in coarse.iter().zip(fine) {
        println!(
            "{coarse:.4} {fine:.4} {:+.2}%",
            100.0 * (coarse / fine - 1.0)
        );
        assert!((coarse / fine - 1.0).abs() < 0.01);
    }
}

/// Lifting line lift slopes, with the tail in the wing's downwash.
#[test]
fn neutral_point_and_moment_match_a_hand_calculation() {
    use std::f64::consts::PI;
    let model = Aerodynamics::new(Grid::FINE).unwrap();
    let (design, flight) = aircraft(&POINT);
    // Helmbold's lift slope of a straight wing.
    let slope = |aspect: f64| 2.0 * PI * aspect / (2.0 + (aspect * aspect + 4.0).sqrt());
    let (wing_area, wing_aspect) = (2.6 * 0.25, 2.6 / 0.25);
    let (tail_area, tail_aspect) = (0.65 * 0.153, 0.65 / 0.153);
    let downwash = 2.0 * slope(wing_aspect) / (PI * wing_aspect);
    let wing = wing_area * slope(wing_aspect);
    let tail = tail_area * slope(tail_aspect) * (1.0 - downwash);
    // Twice the volume of the body, which fills 0.8^2 of its box.
    let body = 2.0 * 0.15 * 0.15 * 1.1 * 0.64;
    let expected = (wing * 0.45 + tail * (0.45 + 0.95) - body) / (wing + tail);
    let actual = model.neutral_point(&design, &flight).unwrap();
    println!("neutral point {actual:.4} m, by hand {expected:.4} m");
    assert!((actual - expected).abs() < 0.10 * 0.25);

    // In front of the neutral point, more angle of attack pushes the nose down.
    let more = Flight {
        angle: flight.angle + 0.02,
        ..flight
    };
    let change_about = |x: f64| {
        let [before, after] = [&flight, &more].map(|f| model.forces(&design, f).unwrap());
        after.moment_about(x) - before.moment_about(x)
    };
    assert!(change_about(actual - 0.05) < 0.0);
    assert!(change_about(actual + 0.05) > 0.0);
}

#[test]
fn the_tail_pushes_down_at_the_stall_when_the_nose_is_heavy() {
    let model = Aerodynamics::new(Grid::COARSE).unwrap();
    let (design, _) = aircraft(&POINT);
    let tail_lift = |balance: f64| {
        let stall = model.stall(&design, Lift::Plain, &AIR, 12.0, balance);
        stall.unwrap().tail_lift
    };
    assert!(tail_lift(POINT[4] - 0.10) < 0.0);
    assert!(tail_lift(POINT[4] + 0.10) > 0.0);
}

/// The drag of the wing, tail, and fin adds up from their airfoils at mean lift.
#[test]
fn surface_drag_adds_up_from_the_airfoils() {
    let model = Aerodynamics::new(Grid::FINE).unwrap();
    let (design, flight) = aircraft(&POINT);
    let forces = model.forces(&design, &flight).unwrap();
    let pressure = 0.5 * AIR.density * flight.airspeed.powi(2);
    let drag = |camber: f64, thickness_ratio: f64, area: f64, chord: f64, lift: f64| {
        let reynolds = flight.airspeed * chord * AIR.density / AIR.viscosity;
        let airfoil = Airfoil {
            camber,
            thickness_ratio,
        };
        let section = model.sections().at_lift(&airfoil, Flap::Up, reynolds, lift);
        section.unwrap().drag * area * pressure
    };
    let expected = drag(0.03, 0.13, 0.65, 0.25, forces.lift / (0.65 * pressure))
        + drag(0.0, 0.10, 0.65 * 0.153, 0.153, 0.0)
        + drag(0.0, 0.10, 0.65 * 0.45 * 0.153, 0.153, 0.0);
    println!("{:.4} N, by hand {expected:.4} N", forces.surface_drag);
    assert!((forces.surface_drag / expected - 1.0).abs() < 0.10);
}

/// OptVL 2.6.0 on the same flat wing and tail, with 12 by 50 and 6 by 24 panels on
/// each side, at 2 and 6 degrees. Coefficients are for 1 m2.
#[test]
fn lift_slope_and_induced_drag_match_optvl() {
    const LIFT: [f64; 2] = [0.12255967, 0.36644828];
    const INDUCED_DRAG: [f64; 2] = [0.00076014735, 0.0067859117];
    let model = Aerodynamics::new(Grid::FINE).unwrap();
    let results = [2.0_f64, 6.0].map(|degrees| {
        let mut x = POINT;
        (x[5], x[6], x[13], x[14]) = (0.0, 0.0, degrees.to_radians(), 0.0);
        let (design, flight) = aircraft(&x);
        let forces = model.forces(&design, &flight).unwrap();
        let pressure = 0.5 * AIR.density * flight.airspeed.powi(2);
        [forces.lift / pressure, forces.induced_drag / pressure]
    });
    let slope_error = (results[1][0] - results[0][0]) / (LIFT[1] - LIFT[0]) - 1.0;
    println!("lift slope {:+.2}%", 100.0 * slope_error);
    assert!(slope_error.abs() < 0.01);
    for (result, reference) in results.iter().zip(INDUCED_DRAG) {
        let error = result[1] / reference - 1.0;
        println!("induced drag {:+.2}%", 100.0 * error);
        assert!(error.abs() < 0.01);
    }
}

#[test]
#[ignore = "timing needs a release build and an idle machine"]
fn one_condition_with_gradients_is_fast() {
    let model = Aerodynamics::new(Grid::FINE).unwrap();
    let mut times: Vec<_> = (0..20)
        .map(|_| {
            let start = Instant::now();
            let result = gradient(
                |x: SVector<_, VARIABLES>| {
                    let (design, flight) = aircraft(x.as_slice());
                    model.forces(&design, &flight).unwrap().drag()
                },
                &point(),
            );
            std::hint::black_box(result);
            start.elapsed()
        })
        .collect();
    times.sort();
    println!("one condition with gradients: median {:?}", times[10]);
    assert!(times[10].as_millis() < 20);
}

/// FliTePlat, a 5.5 kg foam aircraft without landing gear. Weishaeupl, McLay, and
/// Sobester, *The Aeronautical Journal* 128 (2024), tables 1 and 2, measured its drag at
/// zero lift in a wind tunnel without propellers. The paper gives the span, wing area,
/// length, and body height. The airfoil, body width, and tail here are guesses from its
/// photographs, and the V tail is an equal area of plain tail. With so many guesses, this
/// only guards the share of drag that comes from fittings.
#[test]
fn drag_of_an_aircraft_in_a_wind_tunnel() {
    const MEASURED: f64 = 0.0503;
    const WING_AREA: f64 = 0.488;
    let (mut design, mut flight) = aircraft(&POINT);
    design.wing.surface = Surface {
        span: 1.96,
        root_chord: 0.311,
        tip_chord: 0.187,
        thickness_ratio: 0.12,
    };
    design.tail.surface = Surface {
        span: 0.50,
        root_chord: 0.15,
        tip_chord: 0.10,
        thickness_ratio: 0.09,
    };
    design.tail.fin = Some(Surface {
        span: 0.23,
        root_chord: 0.18,
        tip_chord: 0.12,
        thickness_ratio: 0.09,
    });
    design.body = Body {
        length: 1.07,
        width: 0.16,
        height: 0.18,
        boom: None,
    };
    flight.airspeed = 20.0;
    flight.angle = 0.0;
    flight.tail_angle = 0.0;
    let forces = Aerodynamics::new(Grid::COARSE)
        .unwrap()
        .forces(&design, &flight)
        .unwrap();
    let force = 0.5 * AIR.density * flight.airspeed.powi(2) * WING_AREA;
    let coefficient = (forces.drag() - forces.induced_drag) / force;
    println!("{coefficient:.4}, measured {MEASURED}");
    assert!((coefficient / MEASURED - 1.0).abs() < 0.40);
}
