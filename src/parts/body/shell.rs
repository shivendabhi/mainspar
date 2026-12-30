//! An oval shell with plywood formers, and a plate above and below the payload.

use super::{Fuselage, Part, PartsError, TOUCHING, along_x, bounds, misfit};
use crate::parts::loft::{ellipse, hole, rectangle};

/// Space between the payload and a mount.
const MOUNT_SPACE: f64 = 0.001;
/// Space between the payload and the opening of a former, on every side.
const OPENING_SPACE: f64 = 0.006;
/// How far a former moves at a time to find a free place.
const STEP: f64 = 0.001;

impl Fuselage<'_> {
    /// The plate above the payload, which holds the wing, and the plate below it.
    pub(super) fn shell_mounts(&self) -> Result<Vec<Part>, PartsError> {
        let name = "wing and gear mounts";
        let density = self.plate(name).density;
        let (hull, design) = (&self.hull, &self.aircraft.design);
        let [_, _, payload_height] = self.brief.mission.payload.size;
        let half_length = 0.5 * design.body.width;
        let [front, rear] = [-1.0, 1.0].map(|side| design.wing.x + side * half_length);
        if front < 0.0 || rear > hull.length() {
            return Err(misfit("body", "mount", design.wing.x));
        }
        let middle = hull.middle(design.wing.x);
        let near = 0.5 * payload_height + MOUNT_SPACE;
        let [wing, gear] = self.sizes.mounts;
        let mounts = [("wing", 1.0, wing), ("gear", -1.0, gear)].map(|(mount, side, thickness)| {
            let far = near + thickness;
            // As wide as fits where the outer face meets the shell.
            let outer = middle + side * far;
            let half_width = hull.cuts(front, rear).into_iter().map(|x| {
                let ([width, height], wall) = (hull.half(x), hull.walls.top());
                let share = (outer - hull.middle(x)) / (height - wall);
                (width - wall) * (1.0 - share * share).max(0.0).sqrt()
            });
            let half_width = half_width.fold(f64::MAX, f64::min);
            if half_width <= TOUCHING {
                return Err(misfit("body", "mount", design.wing.x));
            }
            let at = [0.0, middle + side * 0.5 * (near + far)];
            let solid = along_x(&[front, rear], |_| {
                vec![rectangle(at, [half_width - TOUCHING, 0.5 * thickness])]
            });
            Ok(self.part(format!("body {mount} mount"), name, density, solid))
        });
        mounts.into_iter().collect()
    }

    /// The shell, open at both ends, and its formers, which keep clear of `solids`.
    pub(super) fn shell(&self, wall: f64, solids: &[Part]) -> Result<Vec<Part>, PartsError> {
        let hull = &self.hull;
        let density = self.property("carbon_laminate.density")?;
        let solid = along_x(&hull.cuts(0.0, hull.length()), |x| {
            let ([width, height], at) = (hull.half(x), [0.0, hull.middle(x)]);
            let inside = ellipse(at, [width - wall, height - wall]);
            vec![ellipse(at, [width, height]), hole(inside)]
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
        let density = self.property("plywood.density")?;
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
        let mut taken: Vec<[f64; 2]> = Vec::new();
        let mut parts = Vec::new();
        // As many as the mass list counts, from one end to the other.
        let count = (length / formers.spacing).round() as usize + 1;
        for index in 0..count {
            let wanted = length * index as f64 / (count - 1).max(1) as f64;
            let room = [0.5 * thickness, length - 0.5 * thickness];
            let free = |middle: f64| {
                let faces = [-0.5, 0.5].map(|side| middle + side * thickness);
                let meets =
                    |from: f64, to: f64| faces[0] < to - TOUCHING && from < faces[1] - TOUCHING;
                middle >= room[0]
                    && middle <= room[1]
                    && !taken.iter().any(|&[from, to]| meets(from, to))
                    && solids.iter().all(|part| {
                        let [low, high] = bounds(part);
                        !meets(low[0], high[0]) || faces.iter().all(|&x| passes(part, x))
                    })
            };
            let start = wanted.clamp(room[0], room[1]);
            let steps = (length / STEP) as u32;
            let middle = (0..=steps)
                .flat_map(|step| [-1.0, 1.0].map(|side| start + side * STEP * f64::from(step)))
                .find(|&middle| free(middle))
                .ok_or(misfit("body", "former", wanted))?;
            let [front, rear] = [-0.5, 0.5].map(|side| middle + side * thickness);
            taken.push([front, rear]);
            let places = hull.cuts(front, rear);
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
