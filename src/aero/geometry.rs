//! Nodes of the wing and tail for the vortex lattice.

use crate::Scalar;
use crate::aero::lattice::{Grid, Sheet};
use crate::aero::section;
use crate::design::{Design, Surface, Wing};

/// The wing with its flap up, and the tail.
pub(super) fn sheets<T: Scalar>(design: &Design<T>, grid: Grid, tail_angle: T) -> Vec<Sheet<T>> {
    let tail = &design.tail;
    vec![
        wing_sheet(&design.wing, grid.wing, None),
        sheet(
            &tail.surface,
            tail.dihedral,
            grid.tail,
            [design.wing.x + tail.arm, tail.height],
            |_, _| -tail_angle,
        ),
    ]
}

/// Part of the semispan that the flap covers, from the root.
const FLAP_SPAN: f64 = 0.6;

/// `flap_angle` is in radians, for a flap that is down.
pub(super) fn wing_sheet<T: Scalar>(
    wing: &Wing<T>,
    grid: [usize; 2],
    flap_angle: Option<T>,
) -> Sheet<T> {
    let zero = T::from(0.0);
    sheet(&wing.surface, zero, grid, [wing.x, zero], |span, x| {
        let slope = wing.camber * section::camber_slope(x) + wing.washout * span;
        match flap_angle {
            Some(angle) if x > section::FLAP_HINGE => slope - angle * flap_share(span, grid[1]),
            _ => slope,
        }
    })
}

/// Part of the flap angle that the lattice turns through at a strip edge.
///
/// The angle varies in a straight line between edges. The edges next to the end of
/// the flap turn partly, so that the flap covers [`FLAP_SPAN`] on every grid.
pub(super) fn flap_share(span: f64, strips: usize) -> f64 {
    ((FLAP_SPAN - span) * strips_per_semispan(strips) + 0.5).clamp(0.0, 1.0)
}

/// Inner edge of strip `j`, as a fraction of the semispan.
///
/// The strips are equally wide and stop a quarter of a strip before the tip. Hough
/// ("Remarks on Vortex-Lattice Methods", Journal of Aircraft, 1973) shows that a
/// lattice then gives the right lift and induced drag with few strips.
pub(super) fn strip_edge(j: usize, strips: usize) -> f64 {
    j as f64 / strips_per_semispan(strips)
}

fn strips_per_semispan(strips: usize) -> f64 {
    strips as f64 + 0.25
}

/// Nodes of a surface whose quarter chord line is straight across the span.
///
/// `slope` gives how steeply the surface rises towards the rear, for fractions of the
/// semispan and the chord. Each panel takes the slope at three quarters of its chord,
/// where the lattice applies the flow condition. A few panels then give the lift and
/// moment of a cambered airfoil.
fn sheet<T: Scalar>(
    surface: &Surface<T>,
    dihedral: T,
    [chordwise, spanwise]: [usize; 2],
    [quarter_chord, height]: [T; 2],
    slope: impl Fn(f64, f64) -> T,
) -> Sheet<T> {
    let panel = 1.0 / chordwise as f64;
    let (sin, cos) = dihedral.sin_cos();
    // Nodes of one strip edge, from leading to trailing edge.
    let edge = |j: usize| {
        let span = strip_edge(j, spanwise);
        let chord = surface.chord_at(span);
        let slopes: Vec<T> = (0..chordwise)
            .map(|i| slope(span, (i as f64 + 0.75) * panel))
            .collect();
        // Height above the leading edge.
        let rise_to = |x: f64| -> T {
            slopes
                .iter()
                .enumerate()
                .map(|(i, slope)| *slope * (x - i as f64 * panel).clamp(0.0, panel))
                .sum()
        };
        let quarter = rise_to(0.25);
        let out = surface.span * (0.5 * span);
        (0..=chordwise)
            .map(|i| {
                let x = i as f64 * panel;
                [
                    quarter_chord + chord * (x - 0.25),
                    out * cos,
                    height + out * sin + chord * (rise_to(x) - quarter),
                ]
            })
            .collect::<Vec<_>>()
    };
    let edges: Vec<_> = (0..=spanwise).map(edge).collect();
    Sheet {
        rows: (0..=chordwise)
            .map(|i| edges.iter().map(|edge| edge[i]).collect())
            .collect(),
        dihedral: [cos, sin],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_flap_covers_the_same_span_on_every_grid() {
        for strips in [5, 8, 12, 30] {
            let covered: f64 = (0..strips)
                .map(|j| {
                    let [a, b] = [j, j + 1].map(|j| strip_edge(j, strips));
                    0.5 * (flap_share(a, strips) + flap_share(b, strips)) * (b - a)
                })
                .sum();
            assert!((covered - FLAP_SPAN).abs() < 1e-12, "{covered}");
        }
    }
}
