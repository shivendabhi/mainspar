use std::f64::consts::PI;

use super::*;
use crate::design::{Concept, Lift, Motors, TailShape};
use crate::fixtures::{brief, models};
use crate::power::BATTERY;
use crate::sizing::{Unknowns, evaluate};
use crate::structure::BodyStyle;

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
    let (brief, aircraft) = varied(kind, index);
    let body = BodyParts::new(&brief, &aircraft).unwrap();
    (brief, aircraft, body)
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
fn varied(kind: Kind, index: u32) -> (Brief, Aircraft) {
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
        ("airspeed", 18.0, 40.0, 2.0),
        ("wing_span", 1.5, 4.0, 3.0),
        ("wing_chord", 0.2, 0.4, 5.0),
        ("tail_arm", 0.7, 1.4, 7.0),
        ("tail_span", 0.4, 1.0, 11.0),
        ("boom_diameter", 0.02, 0.045, 13.0),
        ("motor_mass", 0.08, 0.6, 31.0),
        ("battery_mass", 0.3, 2.5, 37.0),
        ("propeller_diameter", 0.25, 0.5, 41.0),
    ];
    for (name, low, high, prime) in ranges {
        design[name] = between(low, high, prime);
    }
    let flown = evaluate(&brief, concept, &models(), &design).unwrap();
    let volume = models().power.battery_volume(&flown.design.power.battery);
    let half_battery = 0.5 * (volume / (size[1] * size[2])).max(0.07);
    let nose = flown.design.body.nose.length;
    let battery_x = nose + half_battery + between(0.0, 0.05, 43.0);
    design.wing_x = battery_x + half_battery + 0.5 * size[0] + between(0.0, 0.05, 47.0);
    let cone = flown.design.body.cone.length;
    design.body_length = design.wing_x + 0.5 * size[0] + cone + between(0.0, 0.1, 53.0);
    let mut aircraft = evaluate(&brief, concept, &models(), &design).unwrap();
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
    let (brief, mut aircraft) = varied(PLAIN, 0);
    let stock = 0.001;
    // A short boom with a small load keeps the stock wall. A thin and long one needs layers.
    for (diameter, thick) in [(0.04, false), (0.009, true)] {
        let boom = aircraft.design.body.boom.as_mut().unwrap();
        (boom.front_diameter, boom.rear_diameter) = (diameter, 0.6 * diameter);
        let boom = *boom;
        let body = BodyParts::new(&brief, &aircraft).unwrap();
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
        let loads = brief.rules.loads(&brief.mission, aircraft.flown.airspeed);
        let construction = brief.style.construction(&brief.properties).unwrap();
        let needed = crate::structure::needed_boom_wall(
            design,
            &construction,
            &loads,
            aircraft.flown.takeoff_mass,
        );
        assert!(wall > needed.unwrap() - 1e-9 && wall < needed.unwrap() + 0.00012);
        // A tube that tapers to the quarter chord and is straight behind it.
        let [front, rear] = [0.5 * diameter, 0.3 * diameter];
        let volume = PI
            * wall
            * (boom.length * (front + rear - wall) + 0.75 * tail.root_chord * (2.0 * rear - wall));
        assert_near(part.volume / volume, 1.0, 2e-3);
        assert_near(part.mass, part.volume * 1550.0, 1e-9);
    }
}

#[test]
fn a_vee_tail_keeps_the_front_of_the_boom_inside_the_body() {
    for style in STYLES {
        let kind = Kind {
            body: style,
            tail: TailShape::Vee,
            ..PLAIN
        };
        let (brief, mut aircraft) = varied(kind, 1);
        aircraft.design.tail.surface.root_chord = 0.05;
        let body = BodyParts::new(&brief, &aircraft).unwrap();
        let [_, high] = bounds(only(&body, "boom")[0]);
        let wall = match style {
            BodyStyle::WoodFrame => 1.5e-5_f64.sqrt(),
            BodyStyle::Shell => 2.0 * 0.338 / 1500.0,
        };
        assert_near(high[2], -wall, 1e-9);
    }
}

/// Skin of two layers on an ellipse that shrinks in the nose and the cone.
#[test]
fn a_shell_has_its_wall_and_its_outline() {
    let (_, aircraft, parts) = built(PLAIN, 0);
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
    assert_near(high[2], 0.0, 1e-9);
    assert_near(low[2], -body.height, 1e-9);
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
        for mount in [upper, lower] {
            assert_near(mount[1][0] - mount[0][0], body.width, 1e-9);
            assert_near(0.5 * (mount[1][0] + mount[0][0]), wing_x, 1e-9);
            assert_near(mount[1][2] - mount[0][2], 0.004, 1e-9);
        }
        let middle = -0.5 * body.height;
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
