//! Checks the power system model on one small aircraft, and its propeller against
//! the wind tunnel measurements in `data/propellers.toml`.

use std::f64::consts::{PI, TAU};

use mainspar::Scalar;
use mainspar::aero::Air;
use mainspar::design::{Battery, Motor, Motors, Power, Propeller};
use mainspar::power::{
    BladeGeometry, OperatingPoint, Places, PowerError, PowerModel, Rotor, Station,
};
use nalgebra::SVector;
use num_dual::gradient;
use serde::Deserialize;

const AIR: Air = Air {
    density: 1.225,
    viscosity: 1.81e-5,
};
const LIMIT: f64 = 0.10;
const VARIABLES: usize = 8;

/// Propeller diameter and pitch, motor mass, torque constant (900 rpm/V), battery
/// mass, full battery voltage (4 cells), airspeed, and shaft speed (6000 rpm).
const POINT: [f64; VARIABLES] = [0.28, 0.19, 0.15, 0.01061, 0.62, 16.8, 18.0, 628.3];

fn power<T: Scalar>(x: &[T]) -> Power<T> {
    Power {
        propeller: Propeller {
            diameter: x[0],
            pitch: x[1],
        },
        motor: Motor {
            mass: x[2],
            torque_constant: x[3],
        },
        battery: Battery {
            mass: x[4],
            voltage: x[5],
        },
    }
}

fn operate<T: Scalar>(model: &PowerModel, motors: Motors, x: &[T]) -> OperatingPoint<T> {
    model
        .operate(&power(x), motors, AIR, x[6], x[7])
        .expect("the point is inside the airfoil table")
}

#[derive(Deserialize)]
struct Measurements {
    prop: Vec<Measured>,
    /// More runs of the propellers in `prop`.
    other_speeds: Vec<OtherSpeeds>,
    more_propellers: Vec<Measured>,
}

#[derive(Deserialize)]
struct Measured {
    name: String,
    diameter_m: f64,
    pitch_m: f64,
    /// Radius and chord over tip radius, and twist in degrees.
    geometry: Vec<[f64; 3]>,
    run: Vec<Run>,
}

#[derive(Deserialize)]
struct OtherSpeeds {
    name: String,
    run: Vec<Run>,
}

#[derive(Deserialize)]
struct Run {
    rpm: f64,
    /// Advance ratio, thrust coefficient, power coefficient, and efficiency.
    data: Vec<[f64; 4]>,
}

fn measurements() -> Measurements {
    toml::from_str(include_str!("../data/propellers.toml")).unwrap()
}

impl Measured {
    fn blade(&self) -> BladeGeometry {
        BladeGeometry {
            stations: self
                .geometry
                .iter()
                .map(|&[radius, chord, twist]| Station {
                    radius,
                    chord,
                    twist: twist.to_radians(),
                })
                .collect(),
        }
    }

    /// The blade that sizing would give this propeller: the mean chord, and the
    /// twist of a constant pitch.
    fn sizing_blade(&self) -> BladeGeometry {
        #[derive(Deserialize)]
        struct File {
            mean_blade: Table,
        }
        #[derive(Deserialize)]
        struct Table {
            stations: Vec<[f64; 2]>,
        }
        let file: File = toml::from_str(include_str!("../data/propellers.toml")).unwrap();
        BladeGeometry {
            stations: file
                .mean_blade
                .stations
                .iter()
                .map(|&[radius, chord]| Station {
                    radius,
                    chord,
                    twist: (self.pitch_m / (PI * self.diameter_m * radius)).atan(),
                })
                .collect(),
        }
    }
}

/// The relative errors of thrust and power coefficient, with a printed row.
fn compare(
    model: &PowerModel,
    blade: &BladeGeometry,
    diameter: f64,
    rpm: f64,
    [j, ct, cp, _]: [f64; 4],
) -> (f64, f64, String) {
    let revolutions = rpm / 60.0;
    let speed = TAU * revolutions;
    let Rotor { thrust, torque } = model
        .propeller(blade, diameter, AIR, j * revolutions * diameter, speed)
        .unwrap();
    let our_ct = thrust / (AIR.density * revolutions.powi(2) * diameter.powi(4));
    let our_cp = torque * speed / (AIR.density * revolutions.powi(3) * diameter.powi(5));
    let (thrust_error, power_error) = (our_ct / ct - 1.0, our_cp / cp - 1.0);
    let row = format!(
        "J {j:.3}  CT {ct:.4} {our_ct:.4} {:+5.1}%  CP {cp:.4} {our_cp:.4} {:+5.1}%",
        thrust_error * 100.0,
        power_error * 100.0
    );
    (thrust_error, power_error, row)
}

/// The largest relative errors of thrust, power, and efficiency, for the measured blade and
/// for the blade that sizing would use.
///
/// They are over the working range, which runs from 0.6 of the advance ratio of greatest
/// efficiency up to that advance ratio. Run with `--nocapture` to see the table.
fn worst_errors(model: &PowerModel, propeller: &Measured) -> [[f64; 3]; 2] {
    let mut worst = [[0.0_f64; 3]; 2];
    for run in &propeller.run {
        let peak = run
            .data
            .iter()
            .max_by(|a, b| a[3].total_cmp(&b[3]))
            .unwrap()[0];
        let blades = [propeller.blade(), propeller.sizing_blade()];
        for ((name, blade), worst) in ["measured", "sizing"].iter().zip(&blades).zip(&mut worst) {
            println!("{}, {} rpm, {name} blade", propeller.name, run.rpm);
            for &row in &run.data {
                if row[0] < 0.6 * peak || row[0] > peak {
                    continue;
                }
                let (thrust, power, line) =
                    compare(model, blade, propeller.diameter_m, run.rpm, row);
                println!("  {line}");
                let efficiency = (1.0 + thrust) / (1.0 + power) - 1.0;
                for (worst, error) in worst.iter_mut().zip([thrust, power, efficiency]) {
                    *worst = worst.max(error.abs());
                }
            }
        }
    }
    println!("worst errors of {}: {worst:.3?}", propeller.name);
    worst
}

#[test]
fn thrust_and_power_match_three_measured_propellers() {
    let model = PowerModel::new().unwrap();
    for propeller in measurements().prop {
        let [measured, _] = worst_errors(&model, &propeller);
        assert!(
            measured.iter().all(|error| *error < LIMIT),
            "{}",
            propeller.name
        );
    }
}

/// Efficiency decides the battery mass, so it must hold for the sizing blade too.
///
/// The sizer picks the shaft speed that gives the thrust it needs, so the limit is on
/// efficiency only.
#[test]
fn efficiency_matches_nine_more_propellers() {
    let model = PowerModel::new().unwrap();
    for propeller in measurements().more_propellers {
        for [_, _, efficiency] in worst_errors(&model, &propeller) {
            assert!(efficiency < LIMIT, "{}", propeller.name);
        }
    }
}

#[test]
fn efficiency_holds_at_other_speeds() {
    let model = PowerModel::new().unwrap();
    let measurements = measurements();
    for other in measurements.other_speeds {
        let propeller = measurements
            .prop
            .iter()
            .find(|propeller| propeller.name == other.name)
            .unwrap();
        // Some of these runs stop before the greatest efficiency, so take it from all runs.
        let peak = propeller
            .run
            .iter()
            .flat_map(|run| &run.data)
            .max_by(|a, b| a[3].total_cmp(&b[3]))
            .unwrap()[0];
        for run in other.run {
            let mut greatest = 0.0_f64;
            for &row in &run.data {
                if row[0] < 0.6 * peak || row[0] > peak {
                    continue;
                }
                let (thrust, power, line) = compare(
                    &model,
                    &propeller.blade(),
                    propeller.diameter_m,
                    run.rpm,
                    row,
                );
                println!("{}, {} rpm  {line}", propeller.name, run.rpm);
                let efficiency = (1.0 + thrust) / (1.0 + power) - 1.0;
                assert!(efficiency.abs() < LIMIT, "{}, {} rpm", other.name, run.rpm);
                greatest = greatest.max(thrust.abs());
            }
            assert!(greatest > 0.0, "no point of {} was compared", other.name);
            println!(
                "greatest thrust error of {} at {} rpm: {:.1}%",
                other.name,
                run.rpm,
                greatest * 100.0
            );
        }
    }
}

/// The exponents of thrust with diameter, and of its coefficient with shaft speed. The wind
/// tunnel gives 5.1 to 5.2, and 0.19. The expected values are those of the model.
#[test]
fn thrust_grows_with_size_and_speed() {
    const LARGER: f64 = 1.1;
    const SPEEDS: [f64; 2] = [5018.0, 6519.0];
    let model = PowerModel::new().unwrap();
    let measurements = measurements();
    let propeller = &measurements.prop[0];
    assert_eq!(propeller.name, "APC Thin Electric 10x7");
    let coefficient = |blade: &BladeGeometry, scale: f64, rpm: f64, advance: f64| {
        let diameter = propeller.diameter_m * scale;
        let turns = rpm / 60.0;
        let airspeed = advance * turns * diameter;
        let rotor: Rotor<f64> = model
            .propeller(blade, diameter, AIR, airspeed, TAU * turns)
            .unwrap();
        rotor.thrust / (AIR.density * turns * turns * diameter.powi(4))
    };
    for (name, blade, expected) in [
        ("measured", propeller.blade(), [5.29, 0.30]),
        ("sizing", propeller.sizing_blade(), [5.44, 0.35]),
    ] {
        // At the same airspeed and shaft speed, a larger propeller has a lower advance ratio.
        let made = coefficient(&blade, 1.0, SPEEDS[1], 0.45);
        let larger = coefficient(&blade, LARGER, SPEEDS[1], 0.45 / LARGER);
        let with_diameter = 4.0 + (larger / made).ln() / LARGER.ln();
        let [slow, fast] = SPEEDS.map(|rpm| coefficient(&blade, 1.0, rpm, 0.45 / LARGER));
        let with_speed = (fast / slow).ln() / (SPEEDS[1] / SPEEDS[0]).ln();
        println!("{name} blade: {with_diameter:.3} with diameter, {with_speed:.3} with speed");
        assert!((with_diameter - expected[0]).abs() < 0.01);
        assert!((with_speed - expected[1]).abs() < 0.01);
    }
}

#[test]
fn chemical_power_is_useful_power_plus_losses() {
    let model = PowerModel::new().unwrap();
    for motors in [Motors::One, Motors::Two] {
        for airspeed in [0.0, 10.0, 18.0] {
            let mut x = POINT;
            x[6] = airspeed;
            let point = operate(&model, motors, &x);
            let out = point.thrust * airspeed + point.losses.total();
            assert!((point.chemical_power / out - 1.0).abs() < 1e-9);
            // The same from the circuit: open voltage times current.
            let shaft = point.shaft_torque * x[7] * motors.count();
            assert!(point.thrust * airspeed < shaft);
            for loss in [
                point.losses.propeller,
                point.losses.motor,
                point.losses.controller,
                point.losses.battery,
            ] {
                assert!(loss > 0.0, "{loss}");
            }
            let terminal = point.battery_voltage * point.battery_current;
            assert!((terminal / point.battery_power - 1.0).abs() < 1e-9);
        }
    }
}

/// Follows the power from the shaft to the battery with the constants of
/// `data/power.toml`, written out here.
#[test]
fn motor_controller_and_battery_match_a_hand_calculation() {
    let model = PowerModel::new().unwrap();
    let point = operate(&model, Motors::One, &POINT);
    let power = power(&POINT);
    let (mass, constant) = (power.motor.mass, power.motor.torque_constant);
    let near = |actual: f64, expected: f64| {
        assert!(
            (actual / expected - 1.0).abs() < 1e-9,
            "{actual} is not {expected}"
        );
    };
    let resistance = (constant / (0.3851 * mass.powf(0.9712))).powi(2);
    let current = (point.shaft_torque + 0.07647 * mass.powf(0.946)) / constant;
    near(point.motor_current, current);
    let voltage = constant * POINT[7] + current * resistance;
    near(point.motor_voltage, voltage);
    near(
        point.greatest_motor_current,
        6.415 * mass.powf(1.349) / constant,
    );
    near(point.battery_power, voltage * current / 0.93);
}

#[test]
fn two_motors_share_one_battery() {
    let model = PowerModel::new().unwrap();
    let one = operate(&model, Motors::One, &POINT);
    let two = operate(&model, Motors::Two, &POINT);
    assert_eq!(two.thrust, one.thrust * 2.0);
    assert_eq!(two.motor_current, one.motor_current);
    assert_eq!(two.battery_power, one.battery_power * 2.0);
    // Twice the current drops the voltage further.
    assert!(two.battery_current > one.battery_current * 2.0);
    assert!(two.battery_voltage < one.battery_voltage);
}

/// Every output of an operating point, and the masses and energy of its parts.
fn outputs<T: Scalar>(model: &PowerModel, x: &[T]) -> [T; 17] {
    let p = operate(model, Motors::Two, x);
    let nowhere = [T::from(0.0); 3];
    let places = Places {
        motors: nowhere,
        propellers: nowhere,
        controllers: nowhere,
        battery: nowhere,
    };
    let parts = model.mass_items(&power(x), Motors::Two, &places);
    [
        p.thrust,
        p.shaft_torque,
        p.motor_current,
        p.motor_voltage,
        p.greatest_motor_current,
        p.battery_current,
        p.battery_voltage,
        p.greatest_battery_current,
        p.battery_power,
        p.chemical_power,
        p.losses.propeller,
        p.losses.motor,
        p.losses.controller,
        p.losses.battery,
        parts.into_iter().map(|part| part.mass).sum(),
        model.stored_energy(&power(x).battery),
        model.battery_volume(&power(x).battery),
    ]
}

#[test]
fn gradients_match_a_numerical_check() {
    let model = PowerModel::new().unwrap();
    for output in 0..17 {
        let (value, exact) = gradient(
            |x: SVector<_, VARIABLES>| outputs(&model, x.as_slice())[output],
            &SVector::from(POINT),
        );
        for (index, x) in POINT.iter().enumerate() {
            let step = 1e-5 * x;
            let moved = |by: f64| {
                let mut point = POINT;
                point[index] += by;
                outputs(&model, &point)[output]
            };
            let slope = (8.0 * (moved(step) - moved(-step)) - moved(2.0 * step)
                + moved(-2.0 * step))
                / (12.0 * step);
            // Compare the relative change of the result for a relative change of
            // the input.
            let error = (slope - exact[index]).abs() * x / value.abs();
            assert!(
                error < 1e-5,
                "output {output}, variable {index}: {} is not {slope}",
                exact[index]
            );
        }
    }
}

#[test]
fn mass_lines_have_the_names_that_sizing_looks_up() {
    let model = PowerModel::new().unwrap();
    let places = Places {
        motors: [0.1, 0.0, 0.0],
        propellers: [0.0; 3],
        controllers: [0.2, 0.0, 0.0],
        battery: [0.3, 0.0, 0.0],
    };
    let parts = model.mass_items(&power(&POINT), Motors::Two, &places);
    let names: Vec<_> = parts.iter().map(|part| part.name.0.as_ref()).collect();
    assert_eq!(
        names,
        ["motors", "propellers", "speed controllers", "battery"]
    );
    assert_eq!(parts[0].mass, 2.0 * POINT[2]);
    assert_eq!(parts[3].mass, POINT[4]);
    assert_eq!(parts[3].position, places.battery);
    // Two 11 inch APC propellers weigh about 23 g each.
    assert!((0.035..0.060).contains(&parts[1].mass), "{}", parts[1].mass);
}

#[test]
fn limits_and_errors_at_extreme_points() {
    let model = PowerModel::new().unwrap();
    // A motor and battery far too small for this propeller.
    let mut x = POINT;
    (x[2], x[4]) = (0.03, 0.05);
    let point = operate(&model, Motors::One, &x);
    assert!(point.motor_current > point.greatest_motor_current);
    assert!(point.battery_current > point.greatest_battery_current);
    assert!(point.battery_current.is_finite());
    // Turning so slowly that the Reynolds numbers are below the airfoil table.
    let slow = model.operate(&power(&POINT), Motors::One, AIR, 1.0, 40.0);
    assert!(
        matches!(slow, Err(PowerError::OutsidePolar { .. })),
        "{slow:?}"
    );
    let backwards = model.operate(&power(&POINT), Motors::One, AIR, -1.0, 600.0);
    assert_eq!(backwards, Err(PowerError::Speed));
}

/// Run with `cargo test --release --test propulsion -- --ignored --nocapture`.
#[test]
#[ignore = "timing needs a release build and an idle machine"]
fn an_operating_point_with_gradients_takes_under_a_millisecond() {
    let model = PowerModel::new().unwrap();
    let x = SVector::from(POINT);
    let mut times: Vec<f64> = (0..2000)
        .map(|_| {
            let start = std::time::Instant::now();
            let result = gradient(
                |x: SVector<_, VARIABLES>| {
                    operate(&model, Motors::Two, x.as_slice()).chemical_power
                },
                std::hint::black_box(&x),
            );
            std::hint::black_box(result);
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
