use std::collections::HashMap;

use super::loft::Section;
use super::*;
use crate::design::Lift;
use crate::fixtures::{brief, models};
use crate::parallel::in_parallel;
use crate::sizing::size;
use crate::structure::WingStyle;

const STYLES: [WingStyle; 3] = [
    WingStyle::WoodRibs,
    WingStyle::CarbonSparRibs,
    WingStyle::Shell,
];

fn in_style(wing: WingStyle) -> Brief {
    let mut brief = brief();
    brief.style.wing = wing;
    brief
}

/// An aircraft with a tapered wing, whether or not it flies the mission.
fn tapered(brief: &Brief, span: f64) -> Aircraft {
    let mut design = Unknowns::of(brief, Lift::Plain)
        .map(|variable| 0.5 * (variable.usual.0 + variable.usual.1));
    (design.wing_span, design.wing_chord, design.wing_taper) = (span, 0.3, 0.5);
    (design.wing_thickness, design.wing_camber) = (0.12, 0.04);
    evaluate(brief, Concept::default(), &models(), &design).unwrap()
}

/// The section of each solid that lies `y` to the right.
fn cut(wing: &SurfaceParts, y: f64) -> Vec<(&str, Section)> {
    let at = |part: &Part| {
        let pair = part.solid.0.windows(2);
        let pair = pair.into_iter().find(|p| p[0].y <= y && y <= p[1].y)?;
        Some(pair[0].between(&pair[1], (y - pair[0].y) / (pair[1].y - pair[0].y)))
    };
    let parts = wing.parts.iter();
    parts
        .filter_map(|part| Some((&*part.name, at(part)?)))
        .collect()
}

/// Lowest and highest z of a section on the line at `x`, for each stretch inside it.
fn heights(section: &Section, x: f64) -> Vec<[f64; 2]> {
    const STEPS: usize = 8;
    let mut found = Vec::new();
    for edge in section.loops.iter().flatten() {
        let mut from = edge.start();
        for i in 1..=edge.pieces() * STEPS {
            let t = (i - 1) % STEPS + 1;
            let (to, _) = edge.at((i - 1) / STEPS, t as f64 / STEPS as f64);
            if (from[0] > x) != (to[0] > x) {
                found.push(from[1] + (x - from[0]) / (to[0] - from[0]) * (to[1] - from[1]));
            }
            from = to;
        }
    }
    found.sort_by(f64::total_cmp);
    found.chunks(2).map(|pair| [pair[0], pair[1]]).collect()
}

/// Largest and smallest value of one coordinate of a section.
fn extent(section: &Section, axis: usize) -> [f64; 2] {
    let points = || section.loops.iter().flatten().flat_map(|edge| &edge.0);
    let values = || points().map(|point| point[axis]);
    [
        values().fold(f64::MAX, f64::min),
        values().fold(f64::MIN, f64::max),
    ]
}

/// Compares the solids where the web changes its thickness, and in the middle of each rib. The
/// span puts a rib where the web changes, at a place that rounded numbers can miss. Without
/// washout, the faces that two parts share are upright.
#[test]
fn no_two_parts_share_the_same_space() {
    const SPAN: f64 = 1.78;
    const BESIDE: f64 = 3e-5;
    for style in STYLES {
        let brief = in_style(style);
        let mut aircraft = tapered(&brief, SPAN);
        aircraft.wing_flex.build_washout = 0.0;
        let wing = SurfaceParts::wing(&brief, &aircraft).unwrap();
        let ribs = wing.parts.iter().filter(|part| part.line == "wing ribs");
        let ribs = ribs.map(|rib| 0.5 * (rib.solid.0[0].y + rib.solid.0[1].y));
        let places = (0..STRETCHES).map(|i| 0.5 * SPAN * i as f64 / STRETCHES as f64);
        for y in places.chain(ribs.filter(|y| *y >= 0.0)) {
            let solids = cut(&wing, y - 1e-9 * y.signum());
            let ends: Vec<_> = solids.iter().map(|own| extent(&own.1, 0)).collect();
            let front = ends.iter().map(|end| end[0]).fold(f64::MAX, f64::min);
            let rear = ends.iter().map(|end| end[1]).fold(f64::MIN, f64::max);
            let across = (1..100).map(|i| front + (rear - front) * f64::from(i) / 100.0);
            let beside = ends.iter().flatten().flat_map(|x| [x - BESIDE, x + BESIDE]);
            for x in across.chain(beside) {
                let mut all: Vec<_> = solids
                    .iter()
                    .flat_map(|(name, own)| heights(own, x).into_iter().map(move |z| (z, *name)))
                    .collect();
                all.sort_by(|a, b| a.0[0].total_cmp(&b.0[0]));
                for pair in all.windows(2) {
                    let shared = pair[0].0[1] - pair[1].0[0];
                    assert!(shared < 1e-4, "{style:?} {shared} at {x}, {y}: {pair:?}");
                }
            }
            // A line through a hole meets the rib above and below it.
            for (_, rib) in solids.iter().filter(|(name, _)| name.contains("rib")) {
                let [front, rear] = extent(rib, 0);
                for i in 1..100 {
                    let around = heights(rib, front + (rear - front) * f64::from(i) / 100.0);
                    if around.len() == 2 {
                        assert!(around.iter().all(|z| z[1] - z[0] > 0.0029), "{around:?}");
                    }
                }
            }
        }
    }
}

#[test]
fn the_wing_has_its_place_washout_and_lower_tips() {
    const SPAN: f64 = 2.0;
    const TIP_CHORD: f64 = 0.15;
    let brief = in_style(WingStyle::Shell);
    let mut aircraft = tapered(&brief, SPAN);
    aircraft.wing_flex.build_washout = 0.1;
    aircraft.wing_flex.tip_rise = 0.05;
    aircraft.design.wing.x = 0.4;
    let wing = SurfaceParts::wing(&brief, &aircraft).unwrap();
    let skin = |y: f64| {
        let solids = cut(&wing, y);
        let (_, skin) = solids
            .into_iter()
            .find(|(name, _)| *name == "right skin")
            .unwrap();
        skin
    };
    let [front, rear] = extent(&skin(0.0), 0);
    assert!((front - (0.4 - 0.25 * 0.3)).abs() < 1e-3 && (rear - front - 0.3).abs() < 1e-3);
    // The nose points down by 0.1, and the quarter chord lies 0.05 lower.
    let tip = skin(0.5 * SPAN);
    let rear = tip.loops[0][0].start();
    let expected = [
        0.4 + 0.75 * TIP_CHORD * 0.1_f64.cos(),
        0.75 * TIP_CHORD * 0.1_f64.sin() - 0.05,
    ];
    assert!(
        (rear[0] - expected[0]).abs() < 1e-3 && (rear[1] - expected[1]).abs() < 1e-3,
        "{rear:?} {expected:?}"
    );
    // In every style, both halves reach from tip to tip and no farther.
    for style in STYLES {
        let brief = in_style(style);
        let wing = SurfaceParts::wing(&brief, &tapered(&brief, SPAN)).unwrap();
        let ends = wing
            .parts
            .iter()
            .flat_map(|part| part.solid.0.iter().map(|own| own.y));
        let (low, high) = (ends.clone().fold(0.0, f64::min), ends.fold(0.0, f64::max));
        assert!((low + 0.5 * SPAN).abs() < 1e-9 && (high - 0.5 * SPAN).abs() < 1e-9);
    }
}

#[test]
fn the_spar_carries_what_sizing_asks_for() {
    for style in STYLES {
        let brief = in_style(style);
        let aircraft = tapered(&brief, 2.0);
        let wing = SurfaceParts::wing(&brief, &aircraft).unwrap();
        for needed in &aircraft.wing_flex.spar {
            let solids = cut(&wing, needed.fraction);
            let cap = |name: &str| {
                let (_, cap) = solids.iter().find(|(own, _)| *own == name).unwrap();
                let [area, _, z] = cap.moments();
                (area, z / area)
            };
            let ((area, upper), (_, lower)) = (cap("right upper cap"), cap("right lower cap"));
            let depth = (upper - lower) / needed.depth;
            let reserve = area / needed.cap_area * depth.min(depth * depth);
            assert!(reserve > 0.99, "{style:?} {reserve} at {}", needed.fraction);
            let stretch = ((needed.fraction * 4.0).ceil() as usize).max(1) - 1;
            assert!(wing.web_thicknesses[stretch] > needed.web_thickness - 1e-9);
        }
    }
}

/// Number and text of an entity in a STEP file, and the numbers of those that it refers to.
fn references(entity: &str) -> Vec<usize> {
    let after = entity.split('#').skip(1);
    let digits = after.map(|own| own.split(|c: char| !c.is_ascii_digit()).next().unwrap());
    digits.map(|own| own.parse().unwrap()).collect()
}

/// Every edge belongs to two faces, which pass it in opposite directions. Flat ends look away
/// from the solid. Lengths are in millimetres.
#[test]
fn a_step_file_has_closed_solids() {
    for style in STYLES {
        let brief = in_style(style);
        let wing = SurfaceParts::wing(&brief, &tapered(&brief, 2.0)).unwrap();
        let step = wing.step();
        assert_eq!(
            step.matches("MANIFOLD_SOLID_BREP").count(),
            wing.parts.len()
        );
        let entities: HashMap<usize, &str> = step
            .lines()
            .filter_map(|line| line.strip_prefix('#')?.split_once('='))
            .map(|(number, entity)| (number.parse().unwrap(), entity))
            .collect();
        let mut uses: HashMap<usize, [usize; 2]> = HashMap::new();
        for edge in entities
            .values()
            .filter(|own| own.starts_with("ORIENTED_EDGE"))
        {
            uses.entry(references(edge)[0]).or_default()[usize::from(edge.contains(".T."))] += 1;
        }
        assert_eq!(uses.len(), step.matches("EDGE_CURVE(").count());
        assert!(uses.values().all(|uses| *uses == [1, 1]));

        let y_of = |number: usize| -> f64 {
            let [_, y, _] = entities[&number]
                .split('(')
                .nth(1 + 1)
                .unwrap()
                .split(',')
                .collect::<Vec<_>>()[..]
            else {
                panic!("{}", entities[&number])
            };
            y.parse().unwrap()
        };
        let mut planes: Vec<_> = entities
            .iter()
            .filter(|(_, own)| own.starts_with("PLANE"))
            .collect();
        planes.sort();
        for (ends, part) in planes.chunks(2).zip(&wing.parts) {
            for ((_, plane), (section, out)) in
                ends.iter().zip([(0, -1.0), (part.solid.0.len() - 1, 1.0)])
            {
                let axes = references(entities[&references(plane)[0]]);
                assert!((y_of(axes[0]) - 1000.0 * part.solid.0[section].y).abs() < 1e-6);
                assert_eq!(y_of(axes[1]), out);
            }
        }
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn an_aircraft_with_real_parts_still_flies_the_mission() {
    let (concept, models) = (Concept::default(), models());
    in_parallel(&STYLES, |style| {
        let brief = in_style(*style);
        let Outcome::Solved(ideal) = size(&brief, concept, &models, 1).unwrap() else {
            panic!("no aircraft")
        };
        let built = build(&brief, concept, &models, &ideal).unwrap();
        let mass = built.aircraft.masses.total();
        println!("{style:?} {:.4} {mass:.4}", ideal.masses.total());
        assert!((mass / ideal.masses.total() - 1.0).abs() < 0.005);
        for requirement in &built.aircraft.requirements {
            assert!(requirement.excess < 1e-6, "{requirement:?}");
        }
        let parts = built.wing.masses();
        let items = built.aircraft.masses.items.iter();
        let listed = items.filter(|item| parts.contains_key(&*item.name.0));
        let listed: f64 = listed.map(|item| item.mass).sum();
        assert!((parts.values().sum::<f64>() - listed).abs() < 1e-3 * mass);
    });
}

/// A heavy and fast aircraft needs more than the thinnest sheeting.
#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_skin_is_the_better_one_from_stock() {
    let (concept, models) = (Concept::default(), models());
    let mut brief = in_style(WingStyle::WoodRibs);
    brief.mission.payload.mass = 15.0;
    brief.mission.stall_speed = 20.0;
    let Outcome::Solved(mut ideal) = size(&brief, concept, &models, 1).unwrap() else {
        panic!("no aircraft")
    };
    // Sizing finds 2.5 mm. From here, the better one is the next thicker sheet.
    ideal.unknowns.wing_skin = 0.002;
    let skins = [None, Some(0.0016), Some(0.0024), Some(0.0032)];
    let masses = in_parallel(&skins, |skin| {
        let mut brief = brief.clone();
        brief.fixed.wing_skin = *skin;
        let built = build(&brief, concept, &models, &ideal).ok()?;
        println!(
            "{skin:?} {:?} {}",
            built.aircraft.unknowns.wing_skin,
            built.aircraft.masses.total()
        );
        Some(built.aircraft.masses.total())
    });
    let best = masses[1..]
        .iter()
        .flatten()
        .copied()
        .fold(f64::MAX, f64::min);
    assert!(masses[0].unwrap() < best + 1e-3);
}

#[test]
fn a_better_mass_for_the_wing_is_an_error() {
    for name in ["wing", "wing spar"] {
        let mut brief = brief();
        let ideal = tapered(&brief, 2.0);
        let number = BetterNumber {
            quantity: Quantity::Mass(name.to_owned()),
            value: 0.5,
            source: SourceId(String::new()),
        };
        brief.correct(Concept::default(), &ideal.unknowns, vec![number]);
        let error = build(&brief, Concept::default(), &models(), &ideal).unwrap_err();
        assert_eq!(error, PartsError::MassGiven(name.to_owned()));
    }
}

#[test]
fn a_spar_that_is_too_thick_for_the_wing_is_an_error() {
    let brief = in_style(WingStyle::WoodRibs);
    let mut design = tapered(&brief, 2.0).unknowns;
    (design.wing_span, design.wing_chord, design.wing_thickness) = (4.5, 0.2, 0.09);
    let aircraft = evaluate(&brief, Concept::default(), &models(), &design).unwrap();
    let error = SurfaceParts::wing(&brief, &aircraft).unwrap_err();
    let (part, distance) = ("spar", 0.0);
    assert_eq!(error, PartsError::DoesNotFit { part, distance });
}
