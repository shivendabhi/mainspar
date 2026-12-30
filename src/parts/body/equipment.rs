//! What the body carries, as boxes and cylinders.

use std::f64::consts::PI;

use super::hull::{Walls, circle};
use super::{Fuselage, Part, PartsError, Shape, along_x, misfit};
use crate::design::Motors;
use crate::parts::loft::{ellipse, rectangle};
use crate::power::BATTERY;
use crate::sizing::{AVIONICS_LENGTH, Models, battery_length};

/// Diameter of a motor of 1 kg. It grows with the cube root of the mass.
const MOTOR_DIAMETER: f64 = 0.075;
const MOTOR_DENSITY: f64 = 4000.0;
/// Space between a propeller beside the body and the body.
const PROPELLER_SPACE: f64 = 0.02;

impl Fuselage<'_> {
    pub(super) fn equipment(&self, models: &Models) -> Result<Vec<Part>, PartsError> {
        let design = &self.aircraft.design;
        let size @ [length, width, height] = self.brief.mission.payload.size;
        // In the middle of the body, or on the floor where that reaches higher.
        let floor = match self.hull.walls {
            Walls::Truss(sticks) => self.floor_top(sticks.level),
            Walls::Shell(_) => self.hull.bottom(),
        };
        let z = (self.hull.top - 0.5 * design.body.height).max(floor + 0.5 * height);

        let (mass, x) = self.listed(BATTERY);
        let volume = models.power.battery_volume(&design.power.battery);
        let half = 0.5 * battery_length(volume, size);
        let ends = [x - half, x + half];
        let battery = self.boxed("battery", mass, ends, [width, height], z)?;

        let (mass, x) = self.listed("payload");
        let ends = [x - 0.5 * length, x + 0.5 * length];
        let payload = self.boxed("payload", mass, ends, [width, height], z)?;

        // The avionics end early where the bulkhead or the boom starts.
        let (mass, x) = self.listed("avionics");
        let front = x - 0.5 * AVIONICS_LENGTH;
        let mut stop = self.boom_start();
        if let Walls::Truss(_) = self.hull.walls {
            stop -= self.plate("firewall and bulkhead").thickness;
        }
        let rear = stop.min(front + AVIONICS_LENGTH);
        if rear <= front {
            return Err(misfit("body", "avionics", front));
        }
        // As large as the walls leave room for where the box ends.
        let scale = match self.hull.walls {
            Walls::Shell(_) => self.hull.scale(rear),
            Walls::Truss(sticks) => {
                let [across, up] = self.hull.half(rear);
                let room = [
                    across - sticks.beside(),
                    up - sticks.longeron.max(sticks.level),
                ];
                (2.0 * (room[0] / width).min(room[1] / height)).min(1.0)
            }
        };
        // No higher and no lower than the payload, to stay under the wing mount and above the
        // floor.
        let middle = self.hull.middle(rear);
        let high = (middle + 0.5 * scale * height).min(z + 0.5 * height);
        let low = (middle - 0.5 * scale * height).max(z - 0.5 * height);
        if scale <= 0.0 || high <= low {
            return Err(misfit("body", "avionics", rear));
        }
        let section = [scale * width, high - low];
        let avionics = self.boxed("avionics", mass, [front, rear], section, 0.5 * (low + high))?;

        let mut parts = vec![battery, payload, avionics];
        parts.extend(self.motors()?);
        Ok(parts)
    }

    /// Mass of a line of the mass list, and where it lies along the body.
    fn listed(&self, line: &str) -> (f64, f64) {
        let mut items = self.aircraft.masses.items.iter();
        let item = items.find(|item| item.name.0 == line);
        let item = item.expect("every aircraft has this equipment");
        (item.mass, item.position[0])
    }

    /// A box inside the body.
    fn boxed(
        &self,
        line: &'static str,
        mass: f64,
        [front, rear]: [f64; 2],
        [width, height]: [f64; 2],
        z: f64,
    ) -> Result<Part, PartsError> {
        let half = [0.5 * width, 0.5 * height];
        let corners = [-1.0, 1.0].map(|up| [half[0], z + up * half[1]]);
        self.inside(line, [front, rear], &corners)?;
        let solid = along_x(&[front, rear], |_| vec![rectangle([0.0, z], half)]);
        Ok(carried(format!("equipment {line}"), line, mass, solid))
    }

    /// Refuses what does not fit inside the walls. `points` of y and z lie around one half of it
    /// or all of it.
    fn inside(
        &self,
        name: &'static str,
        [front, rear]: [f64; 2],
        points: &[[f64; 2]],
    ) -> Result<(), PartsError> {
        let length = self.hull.length();
        let places = self.hull.cuts(front, rear).into_iter();
        let mut wrong = places.filter(|&x| x < 0.0 || x > length || !self.hull.holds(x, points));
        if let Some(x) = wrong.next() {
            return Err(misfit("body", name, x));
        }
        Ok(())
    }

    /// One motor in the nose, or one on each side of the body in front of the wing.
    fn motors(&self) -> Result<Vec<Part>, PartsError> {
        let design = &self.aircraft.design;
        let (mass, x) = self.listed("motors");
        // Only motors on the wing have pods.
        let mut items = self.aircraft.masses.items.iter();
        let pods = items.any(|item| item.name.0 == "motor pods");
        let motors = if pods { Motors::Two } else { Motors::One };
        let each = mass / motors.count();
        let radius = 0.5 * MOTOR_DIAMETER * each.cbrt();
        let length = each / MOTOR_DENSITY / (PI * radius * radius);
        let [front, rear] = [x - 0.5 * length, x + 0.5 * length];
        let middle = self.hull.top - 0.5 * design.body.height;
        let places = match motors {
            Motors::One => {
                self.inside("motor", [front, rear], &circle([0.0, middle], radius))?;
                vec![("motor", 0.0, middle)]
            }
            Motors::Two => {
                let out = 0.5 * (design.body.width + design.power.propeller.diameter);
                let out = out + PROPELLER_SPACE;
                vec![("right motor", out, 0.0), ("left motor", -out, 0.0)]
            }
        };
        let motors = places.into_iter().map(|(name, y, z)| {
            // Own x of a solid along the body points to the left.
            let solid = along_x(&[front, rear], |_| vec![ellipse([-y, z], [radius; 2])]);
            carried(format!("equipment {name}"), "motors", each, solid)
        });
        Ok(motors.collect())
    }
}

fn carried(name: String, line: &str, mass: f64, (solid, frame): Shape) -> Part {
    let density = mass / solid.volume().0;
    Part::new(name, line.to_owned(), density, solid, frame)
}
