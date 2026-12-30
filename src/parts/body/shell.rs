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
        let (hull, body) = (&self.hull, &self.aircraft.design.body);
        let density = property(self.brief, "plywood.density")?;
        let thickness = formers.layup.areal_mass / density;
        // As many as the mass list counts, from one end to the other.
        let last = (hull.length() / formers.spacing).round();
        let [_, width, height] = self.brief.mission.payload.size;
        // The opening shrinks with the body.
        let shares = [
            (width + 2.0 * OPENING_SPACE) / body.width,
            (height + 2.0 * OPENING_SPACE) / body.height,
        ];
        let opening = |half: [f64; 2]| [half[0] * shares[0], half[1] * shares[1]];

        let mut taken = Vec::new();
        let mut parts = Vec::new();
        for index in 0..=last as usize {
            let wanted = hull.length() * index as f64 / last.max(1.0);
            let place = self.free_place(wanted, thickness, &taken, solids, opening);
            let place = place.ok_or(misfit("body", "former", wanted))?;
            taken.push(place);
            let ends = [place - 0.5 * thickness, place + 0.5 * thickness];
            for x in hull.cuts(ends) {
                let ([across, up], at) = (opening(hull.half(x)), hull.middle(x));
                if !hull.holds(x, &[[across, at - up], [across, at + up]]) {
                    return Err(misfit("body", "former", x));
                }
            }
            let solid = hull.solid(ends, |half, middle| {
                let at = [0.0, middle];
                let outline = ellipse(at, half.map(|half| half - wall));
                vec![outline, hole(rectangle(at, opening(half)))]
            });
            let name = format!("body former {}", index + 1);
            parts.push(self.part(name, "formers", density, solid));
        }
        Ok(parts)
    }

    /// The middle of a former, as near to `wanted` as it can be. It stays clear of the formers at
    /// the places `taken`, and `solids` that it meets pass through its opening.
    fn free_place(
        &self,
        wanted: f64,
        thickness: f64,
        taken: &[f64],
        solids: &[Part],
        opening: impl Fn([f64; 2]) -> [f64; 2],
    ) -> Option<f64> {
        let (hull, length) = (&self.hull, self.hull.length());
        let passes = |[low, high]: [[f64; 3]; 2], x: f64| {
            let ([across, up], middle) = (opening(hull.half(x)), hull.middle(x));
            low[1] > -across && high[1] < across && low[2] > middle - up && high[2] < middle + up
        };
        let clear = |part: &Part, [front, rear]: [f64; 2]| {
            let [low, high] = bounds(part);
            let meets = front < high[0] - TOUCHING && low[0] < rear - TOUCHING;
            !meets || [front, rear].iter().all(|&x| passes([low, high], x))
        };
        let apart = |a: f64, b: f64| (a - b).abs() >= thickness - TOUCHING;
        let room = 0.5 * thickness..=length - 0.5 * thickness;
        let start = wanted.clamp(*room.start(), *room.end());
        let steps = 0..=(length / STEP) as u32;
        let mut places =
            steps.flat_map(|step| [-1.0, 1.0].map(|side| start + side * STEP * f64::from(step)));
        places.find(|&place| {
            let ends = [place - 0.5 * thickness, place + 0.5 * thickness];
            room.contains(&place)
                && taken.iter().all(|&other| apart(place, other))
                && solids.iter().all(|part| clear(part, ends))
        })
    }
}
