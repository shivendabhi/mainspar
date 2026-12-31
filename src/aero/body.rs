//! Drag and moment of the body and booms, from handbook methods.

use std::f64::consts::{LN_10, PI};

use crate::Scalar;
use crate::aero::Flight;
use crate::design::{Body, Boom};

/// Drag of the body without its booms, divided by dynamic pressure.
pub(super) fn drag_area<T: Scalar>(body: &Body<T>, flight: &Flight<T>) -> T {
    let perimeter = (body.width + body.height) * 2.0 * body.mean_perimeter();
    part_drag_area(
        body.length,
        (body.width + body.height) * 0.5,
        perimeter * body.length,
        flight,
    )
}

/// Drag of all booms, divided by dynamic pressure.
pub(super) fn boom_drag_area<T: Scalar>(boom: &Boom<T>, flight: &Flight<T>) -> T {
    let diameter = (boom.front_diameter + boom.rear_diameter) * 0.5;
    part_drag_area(boom.length, diameter, diameter * PI * boom.length, flight)
        * f64::from(boom.count)
}

/// Hoerner, *Fluid-Dynamic Drag* (1965), chapter 6, for streamlined bodies with a
/// turbulent boundary layer.
fn part_drag_area<T: Scalar>(length: T, diameter: T, wetted_area: T, flight: &Flight<T>) -> T {
    // The Prandtl-Schlichting friction line.
    let friction = (flight.reynolds(length).ln() / LN_10).powf(-2.58) * 0.455;
    let slenderness = diameter / length;
    let form = slenderness.powf(1.5) * 1.5 + slenderness.powi(3) * 7.0 + 1.0;
    friction * form * wetted_area
}

/// Nose-up moment for each radian of angle of attack, divided by dynamic pressure.
///
/// Munk's result for a slender body alone, without the upwash of the wing. It is
/// twice the volume of the body.
pub(super) fn upsetting_moment<T: Scalar>(body: &Body<T>) -> T {
    let section = body.width * body.height * body.mean_section();
    section * body.length * 2.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aero::Air;
    use crate::design::Taper;

    #[test]
    fn body_drag_matches_hand_calculation() {
        let end = |length| Taper { length, end: 0.5 };
        let body: Body<f64> = Body {
            length: 1.0,
            width: 0.1,
            height: 0.1,
            nose: end(0.2),
            cone: end(0.6),
            boom: None,
        };
        let flight = Flight {
            air: Air {
                density: 1.2,
                viscosity: 1.8e-5,
            },
            airspeed: 15.0,
            angle: 0.0,
            tail_angle: 0.0,
        };
        // Re = 1e6, so Cf = 0.455 / 6^2.58 = 0.004471.
        // The form factor is 1 + 1.5 * 0.031623 + 7 * 0.001 = 1.054434.
        // The tapers lose a quarter of 0.8 m, so the wetted area is 0.4 * 0.8 = 0.32 m2.
        let area = drag_area(&body, &flight);
        assert!((area - 0.0015086).abs() < 1e-6, "{area}");
        // Their mean section is (1 + 0.5 + 0.25) / 3 of the largest, so the volume is
        // 0.01 * (0.2 + 0.8 * 0.58333) = 0.0066667 m3.
        assert!((upsetting_moment(&body) - 0.0133333).abs() < 1e-7);
    }

    /// A streamlined body, with a round nose and a long pointed tail.
    fn streamlined(length: f64, width: f64, height: f64) -> Body<f64> {
        let taper = |share: f64, end| Taper {
            length: share * length,
            end,
        };
        Body {
            length,
            width,
            height,
            nose: taper(0.15, 0.3),
            cone: taper(0.4, 0.2),
            boom: None,
        }
    }

    /// Air that gives a body the Reynolds number `reynolds` at its length.
    fn flight_at(reynolds: f64, length: f64) -> Flight<f64> {
        Flight {
            air: Air {
                density: 1.0,
                viscosity: length / reynolds,
            },
            airspeed: 1.0,
            angle: 0.0,
            tail_angle: 0.0,
        }
    }

    /// NACA Report 540, table II, for a round and a rectangular fuselage alone. Its drag
    /// coefficients use a wing area of 150 square inches, and its Reynolds number a chord
    /// of 5 inches.
    #[test]
    fn drag_matches_two_fuselages_in_a_wind_tunnel() {
        const LENGTH: f64 = 20.156;
        let flight = flight_at(3.1e6 * LENGTH / 5.0, LENGTH);
        for (width, height, coefficient) in [(3.44, 3.44, 0.0041), (2.702, 3.44, 0.0049)] {
            let area = drag_area(&streamlined(LENGTH, width, height), &flight);
            let error = area / (coefficient * 150.0) - 1.0;
            assert!(error.abs() < 0.20, "{width} by {height}: {error}");
        }
    }

    /// NACA Technical Note 614, figure 5, for six polished round bodies 40 inches long and
    /// 8 inches wide. The limits are the least and the greatest drag of the six, divided
    /// by frontal area. Smooth air flows over part of these bodies, and the model takes a
    /// turbulent boundary layer, so it gives more drag than each of them.
    #[test]
    fn drag_is_not_below_polished_round_bodies() {
        let body = streamlined(40.0, 8.0, 8.0);
        for (reynolds, least, greatest) in [
            (1.4e6, 0.057, 0.077),
            (2.8e6, 0.058, 0.073),
            (5.3e6, 0.056, 0.070),
            (10.6e6, 0.0525, 0.064),
            (25e6, 0.046, 0.058),
        ] {
            let drag = drag_area(&body, &flight_at(reynolds, 40.0)) / (PI * 16.0);
            assert!(drag > greatest, "{drag} at {reynolds}");
            assert!(drag < 1.8 * least, "{drag} at {reynolds}");
        }
    }
}
