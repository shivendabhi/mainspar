//! An oval shell with plywood formers, and a plate above and below the payload.

use super::{Fuselage, Part, PartsError, TOUCHING, along_x, bounds, misfit};
use crate::parts::loft::{ellipse, hole, rectangle};
use crate::parts::property;

/// Space between the payload and a mount.
const MOUNT_SPACE: f64 = 0.001;
/// Space between the payload and the opening of a former, on every side.
const OPENING_SPACE: f64 = 0.006;
/// How far a former moves at a time to find a free place.
const STEP: f64 = 0.001;

impl Fuselage<'_> {
    /// The plate above the payload, which holds the wing, and the plate below it.
    pub(super) fn shell_mounts(&self) -> Result<Vec<Part>, PartsError> {
        let (hull, wing_x) = (&self.hull, self.aircraft.design.wing.x);
        let [_, _, payload_height] = self.brief.mission.payload.size;
        let middle = hull.middle(wing_x);
        let near = 0.5 * payload_height + MOUNT_SPACE;
        let [wing, gear] = self.sizes.mounts;
        let mounts = [("wing", 1.0, wing), ("gear", -1.0, gear)].map(|(mount, side, thickness)| {
            let far = near + thickness;
            // As wide as fits where the outer face meets the shell.
            let outer = middle + side * far;
            let half_width = hull.cuts(self.wing_mount).into_iter().map(|x| {
                let ([width, height], wall) = (hull.half(x), hull.walls.top());
                let share = (outer - hull.middle(x)) / (height - wall);
                (width - wall) * (1.0 - share * share).max(0.0).sqrt()
            });
            let half_width = half_width.fold(f64::MAX, f64::min);
            if half_width <= TOUCHING {
                return Err(misfit("body", "mount", wing_x));
            }
            let at = [0.0, middle + side * 0.5 * (near + far)];
            let solid = along_x(&self.wing_mount, |_| {
                vec![rectangle(at, [half_width - TOUCHING, 0.5 * thickness])]
            });
            Ok(self.cut_from(
                "wing and gear mounts",
                &format!("body {mount} mount"),
                solid,
            ))
        });
        mounts.into_iter().collect()
    }

    /// The shell, open at both ends, and its formers, which keep clear of `solids`.
    pub(super) fn shell(&self, wall: f64, solids: &[Part]) -> Result<Vec<Part>, PartsError> {
        let hull = &self.hull;
        let density = property(self.brief, "carbon_laminate.density")?;
        let solid = hull.solid([0.0, hull.length()], |half, middle| {
            let inside = half.map(|half| half - wall);
            let at = [0.0, middle];
            vec![ellipse(at, half), hole(ellipse(at, inside))]
        });
        let mut parts = vec![self.part("body shell".to_owned(), "shell", density, solid)];
        parts.extend(self.formers(wall, solids)?);
        Ok(parts)
    }

    fn formers(&self, wall: f64, solids: &[Part]) -> Result<Vec<Part>, PartsError> {
        let Some(formers) = self.construction.body.formers else {
            return Ok(Vec::new());
        };
        let (hull, length) = (&self.hull, self.hull.length());
        let density = property(self.brief, "plywood.density")?;
        let thickness = formers.layup.areal_mass / density;
        let [_, width, height] = self.brief.mission.payload.size;
        // Half of the width and of the height of the opening at `x`.
        let opening =
            |x: f64| [width, height].map(|size| hull.scale(x) * (0.5 * size + OPENING_SPACE));
        let passes = |part: &Part, x: f64| {
            let [low, high] = bounds(part);
            let ([across, up], middle) = (opening(x), hull.middle(x));
            low[1] > -across && high[1] < across && low[2] > middle - up && high[2] < middle + up
        };
        let mut taken: Vec<f64> = Vec::new();
        let mut parts = Vec::new();
        // As many as the mass list counts, from one end to the other.
        let count = (length / formers.spacing).round() as usize + 1;
        for index in 0..count {
            let wanted = length * index as f64 / (count - 1).max(1) as f64;
            let room = [0.5 * thickness, length - 0.5 * thickness];
            let free = |middle: f64| {
                let [front, rear] = [-0.5, 0.5].map(|side| middle + side * thickness);
                (room[0]..=room[1]).contains(&middle)
                    && taken
                        .iter()
                        .all(|other| (middle - other).abs() >= thickness - TOUCHING)
                    && solids.iter().all(|part| {
                        let [low, high] = bounds(part);
                        let meets = front < high[0] - TOUCHING && low[0] < rear - TOUCHING;
                        !meets || (passes(part, front) && passes(part, rear))
                    })
            };
            let start = wanted.clamp(room[0], room[1]);
            let steps = (length / STEP) as u32;
            let middle = (0..=steps)
                .flat_map(|step| [-1.0, 1.0].map(|side| start + side * STEP * f64::from(step)))
                .find(|&middle| free(middle))
                .ok_or(misfit("body", "former", wanted))?;
            taken.push(middle);
            let [front, rear] = [-0.5, 0.5].map(|side| middle + side * thickness);
            let places = hull.cuts([front, rear]);
            for &x in &places {
                let [across, up] = opening(x);
                let at = hull.middle(x);
                let corners = [[across, at - up], [across, at + up]];
                if !hull.holds(x, &corners) {
                    return Err(misfit("body", "former", x));
                }
            }
            let solid = along_x(&places, |x| {
                let ([width, height], at) = (hull.half(x), [0.0, hull.middle(x)]);
                let outline = ellipse(at, [width - wall, height - wall]);
                vec![outline, hole(rectangle(at, opening(x)))]
            });
            let name = format!("body former {}", index + 1);
            parts.push(self.part(name, "formers", density, solid));
        }
        Ok(parts)
    }
}
