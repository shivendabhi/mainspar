//! Checks the greatest lift of airfoils against wind tunnel tests.
//!
//! The correction in `src/aero/section.rs` is fitted to the first two tables. The third
//! table is not part of the fit.

use mainspar::aero::{Airfoil, Flap, Sections};
use mainspar::material::Properties;

/// Name, camber, thickness ratio, and pairs of Reynolds number and greatest lift
/// coefficient.
type Tested = (&'static str, f64, f64, &'static [(f64, f64)]);

/// Read from the plots of NACA Report 824 (Abbott, von Doenhoff, and Stivers, 1945),
/// pages 132 to 145, smooth surface, to about 0.02.
#[rustfmt::skip]
const HIGH_REYNOLDS: &[Tested] = &[
    ("NACA 0009", 0.0, 0.09, &[(3e6, 1.25), (6e6, 1.32), (9e6, 1.32)]),
    ("NACA 1408", 0.01, 0.08, &[(3e6, 1.335), (6e6, 1.355), (9e6, 1.355)]),
    ("NACA 1410", 0.01, 0.1, &[(3e6, 1.51), (6e6, 1.52), (9e6, 1.51)]),
    ("NACA 1412", 0.01, 0.12, &[(3e6, 1.595), (6e6, 1.59), (9e6, 1.59)]),
    ("NACA 2412", 0.02, 0.12, &[(3e6, 1.59), (6e6, 1.675), (9e6, 1.675)]),
    ("NACA 2415", 0.02, 0.15, &[(3e6, 1.41), (6e6, 1.59), (9e6, 1.63)]),
    ("NACA 2418", 0.02, 0.18, &[(3e6, 1.345), (6e6, 1.47), (9e6, 1.47)]),
    ("NACA 2421", 0.02, 0.21, &[(3e6, 1.245), (6e6, 1.385), (9e6, 1.47)]),
    ("NACA 2424", 0.02, 0.24, &[(3e6, 1.18), (6e6, 1.28), (9e6, 1.295)]),
    ("NACA 4412", 0.04, 0.12, &[(3e6, 1.52), (6e6, 1.635), (9e6, 1.675)]),
    ("NACA 4415", 0.04, 0.15, &[(3e6, 1.42), (6e6, 1.56), (9e6, 1.64)]),
    ("NACA 4418", 0.04, 0.18, &[(3e6, 1.435), (6e6, 1.51), (9e6, 1.54)]),
    ("NACA 4421", 0.04, 0.21, &[(3e6, 1.33), (6e6, 1.425), (9e6, 1.47)]),
    ("NACA 4424", 0.04, 0.24, &[(3e6, 1.28), (6e6, 1.35), (9e6, 1.39)]),
];

/// From the UIUC low-speed airfoil tests, volumes 1 and 2, files LIFT01.TXT and
/// LIFT02.TXT. A test that did not reach the stall is left out.
#[rustfmt::skip]
const LOW_REYNOLDS: &[Tested] = &[
    ("NACA 0009", 0.0, 0.09, &[(0.0406e6, 0.852), (0.0609e6, 0.837), (0.1007e6, 0.844)]),
    ("NACA 6409", 0.06, 0.09, &[(0.0613e6, 1.426), (0.1016e6, 1.445), (0.2024e6, 1.436)]),
    ("NACA 2414", 0.02, 0.14, &[(0.0607e6, 1.14), (0.1009e6, 1.169), (0.2018e6, 1.182), (0.3025e6, 1.228)]),
    ("NACA 2415", 0.02, 0.15, &[(0.0607e6, 1.149), (0.1011e6, 1.188), (0.2017e6, 1.226), (0.3025e6, 1.303)]),
];

/// From the UIUC low-speed airfoil tests, volumes 3 and 5, for unflapped airfoils with
/// 1.5 to 3.5% camber and less than 10.5% thickness. They are not NACA airfoils, so camber and
/// thickness are from their coordinates.
#[rustfmt::skip]
const NOT_IN_THE_FIT: &[Tested] = &[
    ("S7075 (A)", 0.0229, 0.0901, &[(0.060e6, 1.184), (0.101e6, 1.236), (0.201e6, 1.243), (0.301e6, 1.26)]),
    ("SA7035", 0.0242, 0.0919, &[(0.060e6, 1.148), (0.100e6, 1.176), (0.150e6, 1.188), (0.200e6, 1.212), (0.300e6, 1.252)]),
    ("SA7036 (A)", 0.0311, 0.0920, &[(0.100e6, 1.222), (0.150e6, 1.243), (0.200e6, 1.228), (0.300e6, 1.259)]),
    ("SA7036 (B)", 0.0311, 0.0920, &[(0.100e6, 1.292), (0.150e6, 1.33), (0.200e6, 1.338), (0.300e6, 1.371)]),
    ("SA7038", 0.0330, 0.0920, &[(0.100e6, 1.285), (0.150e6, 1.304), (0.200e6, 1.321), (0.300e6, 1.352)]),
    ("SD7037 (D)", 0.0309, 0.0945, &[(0.059e6, 1.188), (0.099e6, 1.201), (0.197e6, 1.26), (0.296e6, 1.277)]),
    ("SD7080", 0.0245, 0.0915, &[(0.060e6, 1.144), (0.100e6, 1.144), (0.150e6, 1.087), (0.200e6, 1.123), (0.300e6, 1.15)]),
    ("SG6041", 0.0188, 0.0999, &[(0.100e6, 1.152), (0.150e6, 1.167), (0.200e6, 1.222), (0.300e6, 1.292), (0.400e6, 1.34), (0.500e6, 1.363)]),
    ("AG35-r", 0.0239, 0.0872, &[(0.060e6, 1.04), (0.080e6, 1.05), (0.100e6, 1.13), (0.150e6, 1.14), (0.200e6, 1.14), (0.303e6, 1.17)]),
    ("CAL4014L", 0.0195, 0.1000, &[(0.100e6, 1.09), (0.200e6, 1.2), (0.300e6, 1.26), (0.400e6, 1.28), (0.501e6, 1.28)]),
    ("S9000", 0.0229, 0.0901, &[(0.060e6, 1.13), (0.100e6, 1.12), (0.200e6, 1.19), (0.300e6, 1.24), (0.400e6, 1.23), (0.500e6, 1.3)]),
];

/// A NACA 23015 with a sealed plain flap of 25% chord gains this much from 20 degrees of flap at a
/// Reynolds number of 609,000. Read from figure 5 of NACA Technical Note 763 (Ames, 1940), between
/// 15 and 30 degrees, where the greatest lift coefficient goes from 1.09 to 1.50. That is for a wing with an aspect
/// ratio of 6. The test assumes that a section gains the same share.
const FLAP_GAIN: f64 = 1.38;

#[test]
fn a_flap_adds_as_much_lift_as_in_a_test() {
    let sections = Sections::new().unwrap();
    let airfoil = Airfoil {
        camber: 0.0184,
        thickness_ratio: 0.15,
    };
    let [up, down] =
        [Flap::Up, Flap::Down].map(|flap| sections.max_lift(&airfoil, flap, 609e3).unwrap());
    let constants = Properties::parse(include_str!("../data/aerodynamics.toml")).unwrap();
    let range = constants.estimate("max_lift.flap").unwrap();
    let real = FLAP_GAIN / (down / up);
    assert!(range.low < real && real < range.high, "{real}");
}

/// The error of each test, as a share of the measured greatest lift, none of them
/// over `limit`.
fn errors(tables: &[Tested], limit: f64) -> Vec<f64> {
    let sections = Sections::new().unwrap();
    let mut errors = Vec::new();
    for (name, camber, thickness_ratio, points) in tables {
        let airfoil = Airfoil {
            camber: *camber,
            thickness_ratio: *thickness_ratio,
        };
        for (reynolds, measured) in *points {
            let max_lift = sections.max_lift(&airfoil, Flap::Up, *reynolds).unwrap();
            let error = max_lift / measured - 1.0;
            assert!(error.abs() < limit, "{name} at {reynolds}: {error}");
            errors.push(error);
        }
    }
    errors
}

fn root_mean_square(errors: &[f64]) -> f64 {
    (errors.iter().map(|e| e * e).sum::<f64>() / errors.len() as f64).sqrt()
}

#[test]
fn max_lift_matches_airfoil_tests() {
    for tables in [HIGH_REYNOLDS, LOW_REYNOLDS] {
        let rms = root_mean_square(&errors(tables, 0.10));
        assert!(rms < 0.05, "{rms}");
    }
}

#[test]
fn max_lift_matches_other_airfoil_tests() {
    let errors = errors(NOT_IN_THE_FIT, 0.20);
    let count = errors.len() as f64;
    let mean = errors.iter().sum::<f64>() / count;
    let rms = root_mean_square(&errors);
    println!("{count} tests, mean {mean:+.3}, rms {rms:.3}");
    assert!(mean.abs() < 0.05, "{mean}");
    assert!(rms < 0.10, "{rms}");
}
