//! Nodes of the wing and tail for the vortex lattice.

use crate::Scalar;
use crate::aero::airfoil::FLAP_HINGE;
use crate::aero::lattice::{Grid, Sheet, TIP_INSET};
use crate::design::{Design, Surface, Wing};
use crate::loads::{larger, smaller};

/// Least height between the wing and a level tail in the lattice, divided by the width of a strip
/// of the wing. The wake of the wing is a line behind each strip edge, not a sheet, and a tail
/// panel close to a line gets a false force. Against a lattice with five times the strips, half a
/// strip gives the smallest errors in lift, drag, and moment.
const WAKE_GAP: f64 = 0.5;

/// The wing with its flap up, and the tail.
pub(super) fn sheets<T: Scalar>(design: &Design<T>, grid: Grid, tail_angle: T) -> Vec<Sheet<T>> {
    let tail = &design.tail;
    let gap = design.wing.surface.span * (0.5 * WAKE_GAP / strips_per_semispan(grid.wing[1]));
    let height = match tail.fin {
        // The panels of a V tail rise out of the wake.
        None => tail.height,
        Some(_) if tail.height > T::from(0.0) => larger(tail.height, gap),
        Some(_) => smaller(tail.height, -gap),
    };
    vec![
        wing_sheet(&design.wing, grid.wing, None),
        sheet(
            &tail.surface,
            tail.dihedral,
            grid.tail,
            [design.wing.x + tail.arm, height],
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
        let slope = wing.camber * wing.airfoil.lattice_slope(x, grid[0]) + wing.washout * span;
        match flap_angle {
            Some(angle) if x > FLAP_HINGE => slope - angle * flap_share(span, grid[1]),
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
/// The strips are equally wide and stop [`TIP_INSET`] of a strip before the tip.
pub(super) fn strip_edge(j: usize, strips: usize) -> f64 {
    j as f64 / strips_per_semispan(strips)
}

fn strips_per_semispan(strips: usize) -> f64 {
    strips as f64 + TIP_INSET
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
    use crate::aero::Airfoil;
    use crate::aero::lattice::Lattice;
    use crate::fixtures::outline;

    /// Without lift, a very long straight wing has the moment of its airfoil.
    #[test]
    fn the_lattice_has_the_moment_of_the_airfoil() {
        const STRIPS: usize = 8;
        const CAMBER: f64 = 0.03;
        // Its camber is greatest at 63% of the chord.
        let outline = outline(40, 0.12, |x| 0.0635 * (x - x.powi(4)));
        let rear = Airfoil::from_outline("bent at the rear", &outline).unwrap();
        for airfoil in [Airfoil::generic(), rear.into()] {
            let wing = Wing {
                surface: Surface {
                    span: 30.0,
                    root_chord: 0.3,
                    tip_chord: 0.3,
                    thickness_ratio: 0.12,
                },
                airfoil,
                x: 0.0,
                camber: CAMBER,
                washout: 0.0,
                skin: 0.0,
            };
            // The lattice stops short of the tips.
            let area = wing.surface.area() * strip_edge(STRIPS, STRIPS);
            let expected = CAMBER * wing.airfoil.moment_per_camber * wing.surface.root_chord;
            for panels in [4, 8] {
                let sheet = wing_sheet(&wing, [panels, STRIPS], None);
                let mut lattice = Lattice::new(vec![sheet]).unwrap();
                let flow = lattice.solve(CAMBER * wing.airfoil.zero_lift).unwrap();
                let (force, moment) = flow.totals();
                assert!((force.z / area).abs() < 0.005, "{}", force.z / area);
                let share = moment.y / area / expected;
                assert!((share - 1.0).abs() < 0.01, "{panels} panels: {share}");
            }
        }
    }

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
