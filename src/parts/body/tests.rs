use std::f64::consts::PI;

use super::*;
use crate::design::{Concept, Lift, Motors, TailShape};
use crate::fixtures::{brief, models};
use crate::material::Bound;
use crate::parts::SurfaceParts;
use crate::parts::tests::assert_closed;
use crate::power::BATTERY;
use crate::sizing::{Unknowns, evaluate};
use crate::structure::{BodySizes, BodyStyle, sized_body};

const STYLES: [BodyStyle; 2] = [BodyStyle::WoodFrame, BodyStyle::Shell];

/// One kind of aircraft to vary.
#[derive(Debug, Clone, Copy)]
struct Kind {
    body: BodyStyle,
    motors: Motors,
    tail: TailShape,
    gear: bool,
}

fn built(kind: Kind, index: u32) -> (Brief, Aircraft, BodyParts) {
    let models = models();
    let (brief, aircraft) = varied(&models, kind, index);
    let body = body_of(&brief, &models, &aircraft, kind.motors).unwrap();
    (brief, aircraft, body)
}

fn body_of(
    brief: &Brief,
    models: &Models,
    aircraft: &Aircraft,
    motors: Motors,
) -> Result<BodyParts, PartsError> {
    BodyParts::new(
        brief,
        models,
        aircraft,
        motors,
        &SurfaceParts::wing(brief, aircraft)?,
    )
}

/// Height of the top of the body, which touches the wing.
fn top(brief: &Brief, aircraft: &Aircraft) -> f64 {
    let wing = SurfaceParts::wing(brief, aircraft).unwrap();
    under_wing(&wing, 0.5 * aircraft.design.body.width)
}

/// The sizes that the loads of an aircraft ask of its body.
fn sizes(brief: &Brief, aircraft: &Aircraft) -> (BodySizes<f64>, Option<f64>) {
    let construction = brief.style.construction(&brief.properties).unwrap();
    let flown = &aircraft.flown;
    let loads = brief.rules.loads(&brief.mission, flown.airspeed);
    sized_body(&aircraft.design, &construction, &loads, flown.takeoff_mass)
}

const PLAIN: Kind = Kind {
    body: BodyStyle::Shell,
    motors: Motors::One,
    tail: TailShape::Conventional,
    gear: false,
};

/// An aircraft with its own payload, wing, tail, boom, motor, and battery for each `index`.
/// The wing and the body are long enough for the battery and the payload, and the battery lies
/// between the nose and the payload, as sizing would have it.
fn varied(models: &Models, kind: Kind, index: u32) -> (Brief, Aircraft) {
    let share = |prime: f64| (f64::from(index + 1) * prime.sqrt()).fract();
    let between = |low: f64, high: f64, prime: f64| low + share(prime) * (high - low);
    let mut brief = brief();
    brief.style.body = kind.body;
    brief.style.landing_gear = kind.gear;
    brief.mission.payload.mass = between(0.5, 4.0, 17.0);
    let size = [
        between(0.15, 0.4, 19.0),
        between(0.08, 0.16, 23.0),
        between(0.08, 0.14, 29.0),
    ];
    brief.mission.payload.size = size;
    let concept = Concept {
        motors: kind.motors,
        tail: kind.tail,
        ..Concept::default()
    };
    let mut design = Unknowns::of(&brief, Lift::Plain)
        .map(|variable| 0.5 * (variable.usual.0 + variable.usual.1));
    let ranges = [
        ("airspeed", 20.0, 30.0, 2.0),
        ("wing_span", 1.5, 4.0, 3.0),
        ("wing_chord", 0.2, 0.4, 5.0),
        ("tail_arm", 0.7, 1.4, 7.0),
        ("tail_span", 0.4, 1.0, 11.0),
        ("boom_diameter", 0.02, 0.045, 13.0),
        ("battery_mass", 0.3, 2.5, 37.0),
        ("propeller_diameter", 0.25, 0.5, 41.0),
    ];
    for (name, low, high, prime) in ranges {
        design[name] = between(low, high, prime);
    }
    // A heavier aircraft has heavier motors. Sized aircraft have about 60 g and 60 g more for
    // each kilogram of payload, shared between the motors.
    let motors = 0.06 + 0.06 * brief.mission.payload.mass;
    design["motor_mass"] = between(0.7, 1.3, 31.0) * motors / kind.motors.count();
    let flown = evaluate(&brief, concept, models, &design).unwrap();
    let volume = models.power.battery_volume(&flown.design.power.battery);
    let half_battery = 0.5 * (volume / (size[1] * size[2])).max(0.07);
    let nose = flown.design.body.nose.length;
    let battery_x = nose + half_battery + between(0.0, 0.05, 43.0);
    design.wing_x = battery_x + half_battery + 0.5 * size[0] + between(0.0, 0.05, 47.0);
    let cone = flown.design.body.cone.length;
    design.body_length = design.wing_x + 0.5 * size[0] + cone + between(0.0, 0.1, 53.0);
    let mut aircraft = evaluate(&brief, concept, models, &design).unwrap();
    // The airspeed at which the wing lifts what the aircraft weighs.
    for _ in 0..3 {
        design.airspeed *= (aircraft.masses.total() / aircraft.flown.takeoff_mass).sqrt();
        aircraft = evaluate(&brief, concept, models, &design).unwrap();
    }
    aircraft.masses.place(BATTERY, battery_x);
    (brief, aircraft)
}

fn only<'a>(parts: &'a BodyParts, line: &str) -> Vec<&'a Part> {
    let parts = parts.parts.iter();
    parts.filter(|part| part.line == line).collect()
}

#[track_caller]
fn assert_near(value: f64, want: f64, within: f64) {
    assert!((value - want).abs() < within, "{value} is not {want}");
}

#[test]
fn the_boom_has_its_place_and_its_wall_from_stock() {
    let models = models();
    let (brief, mut aircraft) = varied(&models, PLAIN, 0);
    let stock = 0.001;
    // A short boom with a small load keeps the stock wall. A thin and long one needs layers.
    for (diameter, airspeed, thick) in [(0.04, 20.0, false), (0.008, 50.0, true)] {
        // A faster aircraft loads its tail harder.
        aircraft.flown.airspeed = airspeed;
        let boom = aircraft.design.body.boom.as_mut().unwrap();
        (boom.front_diameter, boom.rear_diameter) = (diameter, 0.6 * diameter);
        let boom = *boom;
        let body = body_of(&brief, &models, &aircraft, Motors::One).unwrap();
        let part = only(&body, "boom")[0];
        let design = &aircraft.design;
        let tail = &design.tail.surface;
        let quarter = design.wing.x + design.tail.arm;
        let [low, high] = bounds(part);
        assert_near(low[0], quarter - boom.length, 1e-9);
        assert_near(high[0], quarter + 0.75 * tail.root_chord, 1e-9);
        // The tail sits on the boom.
        let top = design.tail.height - 0.05 * tail.root_chord;
        assert_near(part.centre[2] + 0.3 * diameter, top, 1e-9);
        assert_near(part.centre[1], 0.0, 1e-9);
        let section = &part.solid.0[0];
        let inner = section.loops[1].iter().flat_map(|edge| &edge.0);
        let inner = inner.map(|point| point[0]).fold(f64::MIN, f64::max);
        let wall = 0.5 * diameter - inner;
        let layers = (wall - stock) / 0.00012;
        assert_near(layers, layers.round(), 1e-6);
        assert!((layers > 0.5) == thick, "{diameter} {layers}");
        let needed = sizes(&brief, &aircraft).1.unwrap();
        assert!(wall > needed - 1e-9 && wall < needed + 0.00012);
        // A tube that tapers to the quarter chord and is straight behind it.
        let [front, rear] = [0.5 * diameter, 0.3 * diameter];
        let volume = PI
            * wall
            * (boom.length * (front + rear - wall) + 0.75 * tail.root_chord * (2.0 * rear - wall));
        assert_near(part.volume / volume, 1.0, 2e-3);
        assert_near(part.mass, part.volume * 1550.0, 1e-9);
    }
}

/// The solver lets the boom pass its greatest diameter by a rounding error. The rear end is then
/// a little larger than the body.
#[test]
fn a_boom_at_its_greatest_diameter_fits() {
    let models = models();
    let (brief, mut aircraft) = varied(&models, PLAIN, 0);
    let body = &mut aircraft.design.body;
    body.cone.end = 1.0 + 1e-8;
    let boom = body.boom.as_mut().unwrap();
    boom.front_diameter = 0.7 * body.cone.end * body.width.min(body.height);
    body_of(&brief, &models, &aircraft, PLAIN.motors).unwrap();
}

/// The boom of a tail below the body descends from inside the body to the tail.
#[test]
fn the_boom_of_a_low_tail_leaves_the_body_above_its_floor() {
    let models = models();
    for body in STYLES {
        let kind = Kind { body, ..PLAIN };
        let (brief, mut aircraft) = varied(&models, kind, 0);
        aircraft.design.tail.height = -1.2 * aircraft.design.body.height;
        body_of(&brief, &models, &aircraft, kind.motors).unwrap();
    }
}

/// The boom of a V tail climbs from inside the body to the tail.
#[test]
fn the_wing_touches_the_body_and_the_tail_touches_the_boom() {
    for style in STYLES {
        for tail in [TailShape::Conventional, TailShape::Vee] {
            let kind = Kind {
                body: style,
                tail,
                ..PLAIN
            };
            let (brief, aircraft, body) = built(kind, 1);
            let wing = SurfaceParts::wing(&brief, &aircraft).unwrap();
            let tail = SurfaceParts::tail(&brief, &aircraft).unwrap();
            let design = &aircraft.design;
            let highest = body
                .parts
                .iter()
                .filter(|part| part.line.starts_with("body"))
                .map(|part| bounds(part)[1][2]);
            let highest = highest.fold(f64::MIN, f64::max);
            // The wing is straight between the places where it is cut.
            let out = 0.5 * design.body.width;
            let lowest = [0.0, 0.5 * out, out].map(|y| {
                let cuts = wing.parts.iter().filter_map(|part| part.solid.at(y));
                let edges = cuts.flat_map(|section| section.loops).flatten();
                let heights = edges.flat_map(|edge| edge.0).map(|point| point[1]);
                heights.fold(f64::MAX, f64::min)
            });
            assert_near(lowest[0].min(lowest[2]), highest, 1e-9);
            assert!(lowest[1] > highest - 1e-9);

            let boom = only(&body, "boom")[0];
            let section = boom.solid.0.last().unwrap();
            let edges = section.loops.iter().flatten().flat_map(|edge| &edge.0);
            let highest = edges.map(|point| point[1]).fold(f64::MIN, f64::max);
            let under_tail = design.tail.height - 0.05 * design.tail.surface.root_chord;
            assert_near(highest, under_tail, 1e-9);

            for part in tail.iter().chain([&wing]).flat_map(|own| &own.parts) {
                for other in &body.parts {
                    assert_apart(&[part, other]);
                }
            }
        }
    }
}

/// Whether a point lies inside a part.
fn inside(part: &Part, point: [f64; 3]) -> bool {
    let origin = part.frame.point([0.0; 3]);
    let [x, y, z] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|axis| {
        let axis = part.frame.turn(axis);
        (0..3)
            .map(|i| axis[i] * (point[i] - origin[i]))
            .sum::<f64>()
    });
    let Some(section) = part.solid.at(y) else {
        return false;
    };
    let mut crossings = 0;
    for edge in section.loops.iter().flatten() {
        let steps = if edge.is_line() { 1 } else { 16 };
        let mut from = edge.start();
        for i in 1..=edge.pieces() * steps {
            let (to, _) = edge.at((i - 1) / steps, ((i - 1) % steps + 1) as f64 / steps as f64);
            if (from[1] > z) != (to[1] > z)
                && from[0] + (z - from[1]) / (to[1] - from[1]) * (to[0] - from[0]) > x
            {
                crossings += 1;
            }
            from = to;
        }
    }
    crossings % 2 == 1
}

/// Looks for a point that two parts share, on a grid over where their boxes overlap.
fn assert_apart(parts: &[&Part]) {
    const STEPS: usize = 9;
    // Different on each axis, so that the points do not line up with a shared face.
    const OFFSETS: [f64; 3] = [0.47, 0.31, 0.71];
    let boxes: Vec<_> = parts.iter().map(|part| bounds(part)).collect();
    for i in 0..parts.len() {
        for j in 0..i {
            let low: [f64; 3] = std::array::from_fn(|k| boxes[i][0][k].max(boxes[j][0][k]));
            let high: [f64; 3] = std::array::from_fn(|k| boxes[i][1][k].min(boxes[j][1][k]));
            // A curve through the points of an airfoil can pass its highest point by 0.04 mm.
            if (0..3).any(|k| high[k] - low[k] < 1e-4) {
                continue;
            }
            for n in 0..STEPS.pow(3) {
                let point = std::array::from_fn(|k| {
                    let step = n / STEPS.pow(k as u32) % STEPS;
                    low[k] + (high[k] - low[k]) * (step as f64 + OFFSETS[k]) / STEPS as f64
                });
                assert!(
                    !(inside(parts[i], point) && inside(parts[j], point)),
                    "{} and {} share {point:?}",
                    parts[i].name,
                    parts[j].name
                );
            }
        }
    }
}

const WOOD: Kind = Kind {
    body: BodyStyle::WoodFrame,
    ..PLAIN
};

#[test]
fn a_wood_body_has_longerons_at_its_corners_and_its_plates_in_place() {
    let (brief, aircraft, parts) = built(WOOD, 0);
    let body = aircraft.design.body;
    let (sizes, _) = sizes(&brief, &aircraft);
    let truss = sizes.truss.unwrap();
    let longeron = truss.longeron_area.sqrt();
    let longerons = only(&parts, "body longerons");
    assert_eq!(longerons.len(), 4);
    for part in &longerons {
        assert_near(part.volume, truss.longeron_area * body.length, 1e-12);
        assert_near(part.mass, part.volume * 0.5 * (448.0 + 140.0), 1e-12);
        let [low, high] = bounds(part);
        assert_near(low[0], 0.0, 1e-9);
        assert_near(high[0], body.length, 1e-9);
        assert_near(high[1].max(-low[1]), 0.5 * body.width, 1e-9);
    }
    // The upper ones are flush with the top, and the lower ones with the bottom.
    assert_near(bounds(longerons[0])[1][2], top(&brief, &aircraft), 1e-9);
    let bottom = top(&brief, &aircraft) - body.height;
    assert_near(bounds(longerons[2])[0][2], bottom, 1e-9);
    let walls = only(&parts, "body firewall and bulkhead");
    let thickness = 0.0032;
    assert_near(bounds(walls[0])[1][0], body.nose.length, 1e-9);
    let quarter = aircraft.design.wing.x + aircraft.design.tail.arm;
    let boom = quarter - body.boom.unwrap().length;
    assert_near(bounds(walls[1])[1][0], boom, 1e-9);
    assert_near(bounds(walls[1])[0][0], boom - thickness, 1e-9);
    // Its front face has the whole outline less four corners.
    let section = &walls[0].solid.0[1];
    let [area, _, _] = section.moments();
    assert_near(
        area,
        body.width * body.height - 4.0 * longeron * longeron,
        1e-9,
    );
    let web = truss.level_web_area.sqrt();
    let mounts = only(&parts, "body wing and gear mounts");
    assert_near(bounds(mounts[0])[1][2], top(&brief, &aircraft), 1e-9);
    assert_near(
        bounds(mounts[0])[0][2],
        top(&brief, &aircraft) - sizes.mounts[0],
        1e-9,
    );
    // The posts of the upright walls are as thick as their loads ask.
    let post = only(&parts, "body posts and diagonals").into_iter();
    let post = post
        .filter(|part| part.name.starts_with("body right post"))
        .nth(3)
        .unwrap();
    let [low, high] = bounds(post);
    assert_near(high[1] - low[1], truss.upright_web_area.sqrt(), 1e-9);
    assert_near(high[1], 0.5 * body.width, 1e-9);
    assert_near(bounds(mounts[1])[1][2], bottom, 1e-9);
    for mount in mounts {
        let [low, high] = bounds(mount);
        assert_near(0.5 * (low[0] + high[0]), aircraft.design.wing.x, 1e-9);
        assert_near(high[0] - low[0], body.width, 1e-9);
    }
    let floor = bounds(only(&parts, "body floor")[0]);
    assert_near(floor[0][0], body.nose.length, 1e-9);
    let cone = body.length - body.cone.length;
    let end = (body.nose.length + 0.5 * body.length).min(boom - thickness);
    assert_near(floor[1][0], end.min(cone), 1e-9);
    assert_near(floor[0][2], bottom + web, 1e-9);
}

#[test]
fn the_parts_of_a_wood_body_only_touch() {
    for index in 0..6 {
        let (_, aircraft, parts) = built(WOOD, index);
        let posts = only(&parts, "body posts and diagonals");
        let count = |word: &str| posts.iter().filter(|part| part.name.contains(word)).count();
        // A bay is at most 0.1 m long, and every bay has a diagonal on each side.
        let bays = (aircraft.design.body.length / 0.1) as usize;
        assert!(count("diagonal") >= 4 * bays, "{}", count("diagonal"));
        assert!(count("post") >= 4 * (bays - 1), "{}", count("post"));
        let all: Vec<_> = parts.parts.iter().chain(&parts.equipment).collect();
        assert_apart(&all);
    }
}

/// Skin of two layers on an ellipse that shrinks in the nose and the cone.
#[test]
fn a_shell_has_its_wall_and_its_outline() {
    let (brief, aircraft, parts) = built(PLAIN, 0);
    let body = aircraft.design.body;
    let shell = only(&parts, "body shell")[0];
    let wall = 2.0 * 0.338 / 1500.0;
    let [a, b] = [0.5 * body.width, 0.5 * body.height];
    let lost = 0.5 * (body.nose.length * (1.0 - 0.44) + body.cone.length * (1.0 - 0.47));
    let volume = PI * (wall * (a + b) * (body.length - lost) - wall * wall * body.length);
    assert_near(shell.volume / volume, 1.0, 2e-3);
    let [low, high] = bounds(shell);
    assert_near(low[0], 0.0, 1e-9);
    assert_near(high[0], body.length, 1e-9);
    // The straight part hangs under the wing.
    assert_near(high[2], top(&brief, &aircraft), 1e-9);
    assert_near(low[2], top(&brief, &aircraft) - body.height, 1e-9);
    assert_near(high[1], a, 1e-9);
    assert_near(low[1], -a, 1e-9);
}

#[test]
fn shell_mounts_lie_around_the_payload_and_formers_keep_clear() {
    for index in 0..8 {
        let (brief, aircraft, parts) = built(PLAIN, index);
        let (body, wing_x) = (aircraft.design.body, aircraft.design.wing.x);
        let [_, _, payload_height] = brief.mission.payload.size;
        let mounts = only(&parts, "body wing and gear mounts");
        let [upper, lower] = [bounds(mounts[0]), bounds(mounts[1])];
        for (mount, thickness) in [upper, lower]
            .into_iter()
            .zip(sizes(&brief, &aircraft).0.mounts)
        {
            assert_near(mount[1][0] - mount[0][0], body.width, 1e-9);
            assert_near(0.5 * (mount[1][0] + mount[0][0]), wing_x, 1e-9);
            assert_near(mount[1][2] - mount[0][2], thickness, 1e-9);
        }
        let middle = top(&brief, &aircraft) - 0.5 * body.height;
        assert_near(upper[0][2], middle + 0.5 * payload_height + 0.001, 1e-9);
        assert_near(lower[1][2], middle - 0.5 * payload_height - 0.001, 1e-9);
        // The outer corners touch the inside of the shell.
        let wall = 2.0 * 0.338 / 1500.0;
        let across = (upper[1][1] / (0.5 * body.width - wall)).powi(2);
        let up = ((upper[1][2] - middle) / (0.5 * body.height - wall)).powi(2);
        assert_near(across + up, 1.0, 1e-5);
        let formers = only(&parts, "body formers");
        assert_eq!(formers.len(), (body.length / 0.25).round() as usize + 1);
        for (number, former) in formers.iter().enumerate() {
            let [low, high] = bounds(former);
            assert_near(high[0] - low[0], 0.004, 1e-9);
            assert!(low[0] > -1e-9 && high[0] < body.length + 1e-9);
            assert!(high[0] < upper[0][0] + 1e-6 || low[0] > upper[1][0] - 1e-6);
            for other in &formers[..number] {
                let [from, to] = bounds(other);
                assert!(high[0] < from[0] + 1e-6 || low[0] > to[0] - 1e-6);
            }
        }
        // The first one is at the nose end, and its opening is scaled with the section.
        let section = &formers[0].solid.0[0];
        let hole = section.loops[1].iter().flat_map(|edge| &edge.0);
        let across = hole.map(|point| point[0]).fold(f64::MIN, f64::max);
        let want = 0.44 * (0.5 * brief.mission.payload.size[1] + 0.006);
        assert_near(across, want, 1e-9);
    }
}

#[test]
fn the_wheels_touch_the_ground_and_weigh_what_the_list_has() {
    for style in STYLES {
        let kind = Kind {
            body: style,
            gear: true,
            ..PLAIN
        };
        let (brief, aircraft, parts) = built(kind, 2);
        let design = &aircraft.design;
        let gear = design.landing_gear.unwrap();
        let takeoff = aircraft.flown.takeoff_mass;
        let diameter = gear.wheel_diameter(takeoff);
        let ground = top(&brief, &aircraft) - design.body.height - gear.height;
        let named = |name: &str| parts.parts.iter().find(|part| part.name == name).unwrap();
        for (name, size) in [
            ("right wheel", 1.0),
            ("left wheel", 1.0),
            ("tail wheel", 0.5),
        ] {
            let [low, high] = bounds(named(name));
            assert_near(low[2], ground, 1e-9);
            assert_near(high[2], ground + size * diameter, 1e-9);
            assert_near(high[1] - low[1], 0.3 * size * diameter, 1e-9);
        }
        let [right, left] = ["right wheel", "left wheel"].map(|name| named(name).centre);
        assert_near(right[0], design.wing.x, 1e-9);
        assert_near(right[1], -left[1], 1e-9);
        assert!(right[1] > 0.5 * design.body.width, "{}", right[1]);
        // A strut runs from the body to the wheel, about as long as the drag assumes.
        let strut = named("right gear strut");
        let [low, high] = bounds(strut);
        let length = (high[1] - low[1]).hypot(high[2] - right[2]);
        let ratio = length / gear.strut_length(takeoff);
        assert!(ratio > 0.8 && ratio < 1.3, "{ratio}");
        let section = 6.0 * gear.strut_thickness(takeoff).powi(2);
        assert_near(strut.volume, section * length, 1e-12);
        // The tail wheel lies under the rear end of the boom.
        let boom = bounds(only(&parts, "boom")[0]);
        assert_near(bounds(named("tail wheel"))[1][0], boom[1][0], 1e-9);
        let under =
            only(&parts, "boom")[0].centre[2] - 0.5 * design.body.boom.unwrap().rear_diameter;
        assert_near(bounds(named("tail gear strut"))[1][2], under, 1e-9);
        let listed = aircraft.masses.items.iter();
        let listed = listed.filter(|item| item.name.0 == "landing gear");
        let listed: f64 = listed.map(|item| item.mass).sum();
        assert_near(parts.masses()["landing gear"], listed, 1e-12);
        let all: Vec<_> = parts.parts.iter().chain(&parts.equipment).collect();
        assert_apart(&all);
    }
}

/// The wheels of a heavy aircraft are higher than the bottom of its body.
#[test]
fn a_large_wheel_stays_beside_the_body() {
    let models = models();
    let kind = Kind {
        gear: true,
        ..PLAIN
    };
    let mut beside = 0;
    for index in 0..20 {
        let (brief, mut aircraft) = varied(&models, kind, index);
        aircraft.flown.takeoff_mass *= 2.0;
        let body = body_of(&brief, &models, &aircraft, kind.motors).unwrap();
        let mut wheels = body.parts.iter();
        let wheel = wheels.find(|part| part.name == "right wheel").unwrap();
        let room = bounds(wheel)[0][1] - 0.5 * aircraft.design.body.width;
        assert!(room > -1e-9, "{index} {room}");
        beside += u32::from(room < 1e-9);
    }
    assert!(beside > 0);
}

#[test]
fn the_equipment_has_its_size_its_place_and_its_mass() {
    for (motors, body) in [(Motors::One, STYLES[0]), (Motors::Two, STYLES[1])] {
        let kind = Kind {
            body,
            motors,
            ..PLAIN
        };
        let (brief, aircraft, parts) = built(kind, 3);
        let design = &aircraft.design;
        let [length, width, height] = brief.mission.payload.size;
        let listed = |name: &str| {
            let mut items = aircraft.masses.items.iter();
            items.find(|item| item.name.0 == name).unwrap()
        };
        let named = |name: &str| {
            let name = format!("equipment {name}");
            parts
                .equipment
                .iter()
                .find(|part| part.name == name)
                .unwrap()
        };
        let box_is = |name: &str, [front, rear]: [f64; 2], [wide, tall]: [f64; 2]| {
            let [low, high] = bounds(named(name));
            for (value, want) in [
                (low[0], front),
                (high[0], rear),
                (high[1], 0.5 * wide),
                (low[1], -0.5 * wide),
                (high[2] - low[2], tall),
            ] {
                assert_near(value, want, 1e-9);
            }
        };
        let middle = top(&brief, &aircraft) - 0.5 * design.body.height;
        let volume = models().power.battery_volume(&design.power.battery);
        let half = 0.5 * (volume / (width * height)).max(0.07);
        let x = listed(BATTERY).position[0];
        box_is("battery", [x - half, x + half], [width, height]);
        let ends = [-0.5, 0.5].map(|side| design.wing.x + side * length);
        box_is("payload", ends, [width, height]);
        let z = named("payload").centre[2];
        assert!(z > middle - 1e-9 && z < middle + 0.01, "{z}");
        assert_near(named("battery").centre[2], z, 1e-9);
        let [low, high] = bounds(named("avionics"));
        assert_near(low[0], ends[1], 1e-9);
        assert!(high[0] <= ends[1] + 0.12 + 1e-9 && high[0] > low[0]);
        let [_, payload] = size_of(named("avionics"));
        assert!(payload <= height + 1e-9);
        assert!(high[2] <= bounds(named("payload"))[1][2] + 1e-9);
        for line in [BATTERY, "payload", "avionics"] {
            assert_near(named(line).mass, listed(line).mass, 1e-12);
        }
        let engines: Vec<_> = parts.equipment[3..].iter().collect();
        assert_eq!(engines.len() as f64, motors.count());
        for motor in &engines {
            let each = listed("motors").mass / motors.count();
            let diameter = 0.075 * each.cbrt();
            let [low, high] = bounds(motor);
            assert_near(motor.mass, each, 1e-12);
            assert_near(high[1] - low[1], diameter, 1e-9);
            assert_near(motor.volume / (each / 4000.0), 1.0, 1e-3);
            assert_near(motor.centre[0], listed("motors").position[0], 1e-9);
        }
        match motors {
            Motors::One => assert_near(engines[0].centre[2], middle, 1e-9),
            Motors::Two => {
                let out = 0.5 * design.body.width + 0.5 * design.power.propeller.diameter + 0.02;
                assert_near(engines[0].centre[1], out, 1e-9);
                assert_near(engines[1].centre[1], -out, 1e-9);
                assert_near(engines[0].centre[2], 0.0, 1e-9);
            }
        }
    }
}

#[test]
fn a_long_avionics_box_ends_at_the_bulkhead_and_the_boom() {
    let models = models();
    for body in STYLES {
        let kind = Kind { body, ..PLAIN };
        let (brief, mut aircraft) = varied(&models, kind, 3);
        let boom = aircraft.design.body.boom.unwrap();
        let start = aircraft.design.wing.x + aircraft.design.tail.arm - boom.length;
        aircraft.masses.place("avionics", start - 0.02);
        let parts = body_of(&brief, &models, &aircraft, kind.motors).unwrap();
        let named = parts
            .equipment
            .iter()
            .find(|part| part.name == "equipment avionics");
        let end = match body {
            BodyStyle::Shell => start,
            BodyStyle::WoodFrame => {
                let plates = only(&parts, "body firewall and bulkhead");
                bounds(plates[1])[0][0]
            }
        };
        assert_near(bounds(named.unwrap())[1][0], end, 1e-9);
        assert_apart(
            &parts
                .parts
                .iter()
                .chain(&parts.equipment)
                .collect::<Vec<_>>(),
        );
    }
}

#[test]
fn a_strut_starts_under_the_gear_mount_of_a_wood_body() {
    let models = models();
    let kind = Kind { gear: true, ..WOOD };
    let (brief, mut aircraft) = varied(&models, kind, 2);
    // Fast enough that the wing asks for a thicker plate than the gear.
    aircraft.flown.airspeed = 25.0;
    let [wing, gear] = sizes(&brief, &aircraft).0.mounts;
    assert!(wing > gear + 1e-4, "{wing} {gear}");
    let parts = body_of(&brief, &models, &aircraft, kind.motors).unwrap();
    let mounts = only(&parts, "body wing and gear mounts");
    for (mount, thickness) in mounts.into_iter().zip([wing, gear]) {
        assert_near(size_of(mount)[1], thickness, 1e-9);
    }
    let strut = parts
        .parts
        .iter()
        .find(|part| part.name == "right gear strut");
    let under = top(&brief, &aircraft) - aircraft.design.body.height - gear;
    assert_near(bounds(strut.unwrap())[1][2], under, 1e-9);
}

/// Width and height of a part.
fn size_of(part: &Part) -> [f64; 2] {
    let [low, high] = bounds(part);
    [high[1] - low[1], high[2] - low[2]]
}

#[test]
fn what_would_share_space_or_stick_out_is_refused() {
    let models = models();
    let (brief, mut aircraft) = varied(&models, PLAIN, 0);
    let x = aircraft.design.wing.x;
    aircraft.masses.place(BATTERY, x - 0.1);
    let error = body_of(&brief, &models, &aircraft, Motors::One).unwrap_err();
    assert!(
        matches!(&error, PartsError::Overlap { first, second, .. }
            if first == "equipment battery" && second == "equipment payload"),
        "{error}"
    );
    aircraft.masses.place(BATTERY, 0.02);
    let error = body_of(&brief, &models, &aircraft, Motors::One).unwrap_err();
    assert!(
        error
            .to_string()
            .starts_with("the battery of the body does not fit")
    );

    let refused = |kind: Kind, part: &str, change: fn(&mut Aircraft)| {
        let (brief, mut aircraft) = varied(&models, kind, 0);
        change(&mut aircraft);
        let error = body_of(&brief, &models, &aircraft, kind.motors).unwrap_err();
        let want = format!("the {part} of the body does not fit");
        assert!(error.to_string().starts_with(&want), "{part}: {error}");
    };
    refused(PLAIN, "boom", |aircraft| {
        let boom = aircraft.design.body.boom.as_mut().unwrap();
        boom.front_diameter = 0.9 * aircraft.design.body.height;
    });
    refused(PLAIN, "motor", |aircraft| {
        let mut items = aircraft.masses.items.iter_mut();
        items.find(|item| item.name.0 == "motors").unwrap().mass = 3.0;
    });
    // The longerons reach into the corners of the battery, and the posts do not.
    let kind = Kind {
        tail: TailShape::Vee,
        gear: true,
        ..WOOD
    };
    let (brief, aircraft) = varied(&models, kind, 46);
    let truss = sizes(&brief, &aircraft).0.truss.unwrap();
    assert!(truss.longeron_area > 1e-4 && truss.upright_web_area < 1e-4);
    let error = body_of(&brief, &models, &aircraft, kind.motors).unwrap_err();
    assert!(error.to_string().starts_with("the battery"), "{error}");
}

/// Builders finish the body heavier than planned. The boom is a bought tube.
#[test]
fn the_body_has_its_mass_as_built() {
    let models = models();
    for kind in [PLAIN, WOOD] {
        let (mut brief, aircraft) = varied(&models, kind, 0);
        let planned = body_of(&brief, &models, &aircraft, kind.motors).unwrap();
        let properties = brief
            .properties
            .shifted("allowance.as_built", Bound::High, 1.0);
        brief.properties = properties.unwrap();
        let built = body_of(&brief, &models, &aircraft, kind.motors).unwrap();
        let wanted = brief.properties.get("allowance.as_built").unwrap();
        for (line, mass) in planned.masses() {
            let share = if line == "boom" { 1.0 } else { wanted };
            // A heavier tail also loads the body a little more.
            assert_near(built.masses()[line] / mass, share, 0.1);
        }
    }
}

/// The volume of what the body carries, and of the wheels.
fn carried_volumes(
    brief: &Brief,
    models: &Models,
    aircraft: &Aircraft,
) -> Vec<(&'static str, f64)> {
    let design = &aircraft.design;
    let [length, width, height] = brief.mission.payload.size;
    let volume = models.power.battery_volume(&design.power.battery);
    let battery = width * height * (volume / (width * height)).max(0.07);
    let motors = aircraft.masses.items.iter();
    let motors = motors.filter(|item| item.name.0 == "motors");
    let mut lines = vec![
        ("battery", battery),
        ("payload", length * width * height),
        ("motors", motors.map(|item| item.mass).sum::<f64>() / 4000.0),
    ];
    if let Some(gear) = design.landing_gear {
        let diameter = gear.wheel_diameter(aircraft.flown.takeoff_mass);
        let cylinder = |d: f64| 0.25 * PI * d * d * 0.3 * d;
        let wheels = 2.0 * cylinder(diameter) + cylinder(0.5 * diameter);
        lines.push(("wheels", wheels));
    }
    lines
}

/// Lowest and highest mass of the parts of a line, divided by that in the mass list.
fn share_of_list(body: BodyStyle, line: &str) -> [f64; 2] {
    match (body, line) {
        (_, "body shell" | "body longerons" | "landing gear") => [0.98, 1.01],
        // The wall has whole layers, and the boom goes on under the tail. That is a large share
        // of a short boom.
        (_, "boom") => [1.0, 1.6],
        // The list has formers with a smaller opening than the payload needs.
        (_, "body formers") => [0.4, 0.7],
        // The oval is narrower at the height of a mount than in its middle.
        (BodyStyle::Shell, "body wing and gear mounts") => [0.7, 0.8],
        // These lie between the longerons.
        (BodyStyle::WoodFrame, "body wing and gear mounts") => [0.85, 1.0],
        (_, "body floor") => [0.7, 1.0],
        // The bulkhead is in the cone, where the body is narrower.
        (_, "body firewall and bulkhead") => [0.7, 0.9],
        (_, "body posts and diagonals") => [0.85, 1.1],
        _ => panic!("{line} is new"),
    }
}

/// Builds one varied aircraft and checks it, or gives the reason why it has no parts.
fn check(models: &Models, kind: Kind, index: u32) -> Result<(), PartsError> {
    let (brief, aircraft) = varied(models, kind, index);
    let body = body_of(&brief, models, &aircraft, kind.motors)?;
    let all: Vec<_> = body.parts.iter().chain(&body.equipment).collect();
    assert_closed(&body.step(), all.len());
    assert!(all.iter().all(|part| part.volume > 0.0 && part.mass > 0.0));
    assert_apart(&all);
    for (line, want) in carried_volumes(&brief, models, &aircraft) {
        let own = all.iter().filter(|part| match line {
            "wheels" => part.name.ends_with("wheel"),
            _ => part.line == line,
        });
        let volume: f64 = own.map(|part| part.volume).sum();
        assert_near(volume / want, 1.0, 0.01);
    }
    for (line, mass) in body.masses() {
        let items = aircraft.masses.items.iter();
        let listed = items.filter(|item| item.name.0 == line);
        let share = mass / listed.map(|item| item.mass).sum::<f64>();
        let [low, high] = share_of_list(kind.body, line);
        assert!(share > low && share < high, "{index} {line} {share}");
    }
    Ok(())
}

/// 100 aircraft of each body style, with one motor and two, both tail shapes, and with and
/// without a landing gear.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn varied_bodies_give_closed_solids_apart_or_a_reason() {
    let models = models();
    for body in STYLES {
        let mut refused = Vec::new();
        for index in 0..100 {
            let kind = Kind {
                body,
                motors: [Motors::One, Motors::Two][index as usize % 2],
                tail: [TailShape::Conventional, TailShape::Vee][index as usize / 2 % 2],
                gear: index / 4 % 2 == 1,
            };
            match check(&models, kind, index) {
                Ok(()) => {}
                Err(error @ (PartsError::DoesNotFit { .. } | PartsError::Overlap { .. })) => {
                    refused.push(format!("{kind:?} {index}: {error}"));
                }
                Err(error) => panic!("{kind:?} {index}: {error}"),
            }
        }
        println!("{body:?}: refused {refused:#?}");
        assert!(refused.len() <= 5, "{refused:#?}");
    }
}

#[test]
fn what_is_too_low_for_the_floor_rests_on_it() {
    let models = models();
    let (mut brief, mut aircraft) = varied(&models, WOOD, 0);
    // As high as the body leaves room for.
    let height = aircraft.design.body.height - 0.012;
    brief.mission.payload.size[2] = height;
    aircraft.design.power.battery.mass = 0.3;
    // Room for the avionics on the floor as well.
    aircraft.design.body.length += 0.15;
    aircraft.design.body.boom.as_mut().unwrap().length -= 0.15;
    let parts = body_of(&brief, &models, &aircraft, Motors::One).unwrap();
    let floor = bounds(only(&parts, "body floor")[0])[1][2];
    for part in &parts.equipment[..3] {
        assert_near(bounds(part)[0][2], floor, 1e-9);
    }
}
