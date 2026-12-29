//! Checks the greatest lift of a wing against wind tunnel tests.
//!
//! The wings are from NACA TN 1270 (Neely, Bollech, Westrick, and Graham, 1947),
//! tables I and II, with smooth surfaces and no flaps. All have a span of 15 ft,
//! NACA 44-series airfoils, and an unswept quarter chord line.

use mainspar::aero::{Aerodynamics, Air, Airfoil, Grid};
use mainspar::design::{Lift, Surface, Wing};

struct Tested {
    name: &'static str,
    taper: f64,
    area: f64,
    root_thickness: f64,
    washout_degrees: f64,
    mean_aerodynamic_chord: f64,
    reynolds: f64,
    max_lift: f64,
}

#[rustfmt::skip]
const WINGS: [Tested; 7] = [
    Tested { name: "2.5-8-44,16", taper: 2.5, area: 2.6007, root_thickness: 0.16, washout_degrees: 4.5, mean_aerodynamic_chord: 0.6066, reynolds: 4.32e6, max_lift: 1.54 },
    Tested { name: "2.5-10-44,20", taper: 2.5, area: 2.0804, root_thickness: 0.20, washout_degrees: 3.5, mean_aerodynamic_chord: 0.4852, reynolds: 3.49e6, max_lift: 1.43 },
    Tested { name: "2.5-12-44,24", taper: 2.5, area: 1.7337, root_thickness: 0.24, washout_degrees: 3.0, mean_aerodynamic_chord: 0.4048, reynolds: 2.87e6, max_lift: 1.27 },
    Tested { name: "2.5-8-44,24", taper: 2.5, area: 2.6007, root_thickness: 0.24, washout_degrees: 2.4, mean_aerodynamic_chord: 0.6066, reynolds: 4.32e6, max_lift: 1.37 },
    Tested { name: "3.5-8-44,14.7", taper: 3.5, area: 2.6032, root_thickness: 0.147, washout_degrees: 3.0, mean_aerodynamic_chord: 0.6309, reynolds: 4.00e6, max_lift: 1.54 },
    Tested { name: "3.5-10-44,18.4", taper: 3.5, area: 2.0827, root_thickness: 0.184, washout_degrees: 3.0, mean_aerodynamic_chord: 0.5047, reynolds: 4.00e6, max_lift: 1.45 },
    Tested { name: "3.5-12-44,22.1", taper: 3.5, area: 1.7332, root_thickness: 0.221, washout_degrees: 3.0, mean_aerodynamic_chord: 0.4212, reynolds: 4.00e6, max_lift: 1.33 },
];

const SPAN: f64 = 4.572;
const TIP_THICKNESS: f64 = 0.12;

#[test]
fn max_lift_matches_naca_tn_1270() {
    let model = Aerodynamics::new(Grid::FINE).unwrap();
    let mut worst = 0.0_f64;
    for tested in &WINGS {
        let root_chord = 2.0 * tested.area / (SPAN * (1.0 + 1.0 / tested.taper));
        let wing = Wing {
            surface: Surface {
                span: SPAN,
                root_chord,
                tip_chord: root_chord / tested.taper,
                thickness_ratio: tested.root_thickness,
            },
            airfoil: Airfoil::generic(),
            x: 0.0,
            camber: 0.04,
            washout: tested.washout_degrees.to_radians(),
            skin: 0.0,
        };
        let airspeed = 50.0;
        let air = Air {
            density: 1.2,
            viscosity: 1.2 * airspeed * tested.mean_aerodynamic_chord / tested.reynolds,
        };
        let stall = model
            .wing_stall(&wing, TIP_THICKNESS, Lift::Plain, &air, airspeed)
            .unwrap();
        let max_lift = stall.lift / (0.5 * air.density * airspeed.powi(2) * tested.area);
        let error = max_lift / tested.max_lift - 1.0;
        println!(
            "{:15} measured {:.2} calculated {max_lift:.3} ({:+.1}%) at {:.1} degrees",
            tested.name,
            tested.max_lift,
            100.0 * error,
            stall.angle.to_degrees()
        );
        worst = worst.max(error.abs());
    }
    assert!(worst < 0.10, "the worst error is {:.1}%", 100.0 * worst);
}
