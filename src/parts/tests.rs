use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

use super::loft::Section;
use super::*;
use crate::aero::Airfoil;
use crate::design::{Lift, Motors, Surface, TailShape};
use crate::fixtures::{brief, models};
use crate::parallel::in_parallel;
use crate::sizing::size;
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};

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
    let parts = wing.parts.iter();
    parts
        .filter_map(|part| Some((&*part.name, part.solid.at(y)?)))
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

/// The entities of a STEP file, by their numbers.
fn entities(step: &str) -> HashMap<usize, &str> {
    step.lines()
        .filter_map(|line| line.strip_prefix('#')?.split_once('='))
        .map(|(number, entity)| (number.parse().unwrap(), entity))
        .collect()
}

/// Every edge belongs to two faces, which pass it in opposite directions.
pub(super) fn assert_closed(step: &str, solids: usize) {
    assert_eq!(step.matches("MANIFOLD_SOLID_BREP").count(), solids);
    let mut uses: HashMap<usize, [usize; 2]> = HashMap::new();
    for edge in entities(step)
        .values()
        .filter(|own| own.starts_with("ORIENTED_EDGE"))
    {
        uses.entry(references(edge)[0]).or_default()[usize::from(edge.contains(".T."))] += 1;
    }
    assert_eq!(uses.len(), step.matches("EDGE_CURVE(").count());
    assert!(uses.values().all(|uses| *uses == [1, 1]));
}

/// Flat ends look away from the solid. Lengths are in millimetres.
#[test]
fn a_step_file_has_closed_solids() {
    for style in STYLES {
        let brief = in_style(style);
        let wing = SurfaceParts::wing(&brief, &tapered(&brief, 2.0)).unwrap();
        let step = wing.step();
        assert_closed(&step, wing.parts.len());
        let entities = entities(&step);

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
    let models = models();
    let plain = Concept::default();
    let other = Concept {
        motors: Motors::Two,
        tail: TailShape::Vee,
        ..plain
    };
    let wood = (TailStyle::Film, BodyStyle::WoodFrame);
    let shell = (TailStyle::Shell, BodyStyle::Shell);
    let cases = [
        (WingStyle::WoodRibs, wood, true, plain),
        (WingStyle::CarbonSparRibs, wood, false, other),
        (WingStyle::Shell, shell, false, plain),
        (WingStyle::Shell, shell, true, other),
    ];
    in_parallel(&cases, |&(wing, (tail, body), landing_gear, concept)| {
        let mut brief = brief();
        brief.style = Style {
            wing,
            tail,
            body,
            landing_gear,
        };
        let Outcome::Solved(ideal) = size(&brief, concept, &models, 2).unwrap() else {
            panic!("no aircraft")
        };
        let built = build(&brief, concept, &models, &ideal).unwrap();
        let mass = built.aircraft.masses.total();
        println!("{:?} {:.4} {mass:.4}", brief.style, ideal.masses.total());
        assert!((mass / ideal.masses.total() - 1.0).abs() < 0.05);
        for requirement in &built.aircraft.requirements {
            assert!(requirement.excess < 1e-6, "{requirement:?}");
        }
        let items = &built.aircraft.masses.items;
        for (line, parts) in built.masses() {
            let listed = items.iter().filter(|item| item.name.0 == line);
            let listed: f64 = listed.map(|item| item.mass).sum();
            assert!(
                (parts - listed).abs() < 1e-3 * mass,
                "{line} {parts} {listed}"
            );
        }
        assert_eq!(built.masses().contains_key(LANDING_GEAR), landing_gear);
        let all: Vec<_> = built.parts().chain(&built.body.equipment).collect();
        assert_closed(&built.step(), all.len());
        let names: HashSet<_> = all.iter().map(|part| &part.name).collect();
        assert_eq!(names.len(), all.len());
        for part in built.tail.iter().flat_map(|own| &own.parts) {
            assert!(names.contains(&part.name), "{}", part.name);
        }
    });
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn the_tail_of_a_short_aircraft_stays_behind_its_body() {
    let models = models();
    let mut brief = brief();
    brief.fixed.tail_arm = Some(0.615);
    let Outcome::Solved(ideal) = size(&brief, Concept::default(), &models, 4).unwrap() else {
        panic!("no aircraft")
    };
    let built = build(&brief, Concept::default(), &models, &ideal).unwrap();
    let end = built.aircraft.design.body.length;
    for part in built.tail.iter().flat_map(|own| &own.parts) {
        let [[front, ..], _] = super::body::bounds(part);
        assert!(front > end - 1e-4, "{} {front} {end}", part.name);
    }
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
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_better_mass_for_parts_is_an_error() {
    let Outcome::Solved(ideal) = size(&brief(), Concept::default(), &models(), 1).unwrap() else {
        panic!("no aircraft")
    };
    for name in ["wing", "wing spar", "boom"] {
        let mut brief = brief();
        let number = BetterNumber {
            quantity: Quantity::Mass(name.to_owned()),
            value: 0.5,
            source: SourceId(String::new()),
        };
        brief.correct(Concept::default(), &ideal.unknowns, vec![number]);
        let error = build(&brief, Concept::default(), &models(), &ideal).unwrap_err();
        assert_eq!(error, PartsError::MassGiven(name.to_owned()));
    }
    // The parts have no better mass for the landing gear than a scale does.
    let mut brief = brief();
    brief.style.landing_gear = true;
    let number = BetterNumber {
        quantity: Quantity::Mass(LANDING_GEAR.to_owned()),
        value: 0.3,
        source: SourceId(String::new()),
    };
    let ideal = match size(&brief, Concept::default(), &models(), 1).unwrap() {
        Outcome::Solved(ideal) => ideal,
        other => panic!("{other:?}"),
    };
    brief.correct(Concept::default(), &ideal.unknowns, vec![number]);
    build(&brief, Concept::default(), &models(), &ideal).unwrap();
}

#[test]
fn a_spar_that_is_too_thick_for_the_wing_is_an_error() {
    let brief = in_style(WingStyle::WoodRibs);
    let mut design = tapered(&brief, 2.0).unknowns;
    (design.wing_span, design.wing_chord, design.wing_thickness) = (4.5, 0.2, 0.09);
    let aircraft = evaluate(&brief, Concept::default(), &models(), &design).unwrap();
    let error = SurfaceParts::wing(&brief, &aircraft).unwrap_err();
    assert_eq!(
        error.to_string(),
        "the spar of the wing does not fit 0.000 m from the root"
    );
}

const TAILS: [TailStyle; 2] = [TailStyle::Film, TailStyle::Shell];
const SHAPES: [TailShape; 2] = [TailShape::Conventional, TailShape::Vee];

/// An aircraft with its own wing, tail arm, tail span, and airspeed for each `index`.
fn varied(brief: &Brief, tail: TailShape, index: u32) -> Aircraft {
    let mut design = Unknowns::of(brief, Lift::Plain)
        .map(|variable| 0.5 * (variable.usual.0 + variable.usual.1));
    let ranges = [
        ("airspeed", 15.0, 45.0, 2.0),
        ("wing_span", 1.0, 4.0, 3.0),
        ("wing_chord", 0.15, 0.4, 5.0),
        ("wing_x", 0.4, 0.8, 7.0),
        ("tail_arm", 0.6, 1.5, 11.0),
        ("tail_span", 0.3, 1.5, 13.0),
    ];
    for (name, low, high, prime) in ranges {
        let share = (f64::from(index + 1) * f64::sqrt(prime)).fract();
        design[name] = low + share * (high - low);
    }
    let concept = Concept {
        tail,
        ..Concept::default()
    };
    evaluate(brief, concept, &models(), &design).unwrap()
}

/// Volume that the shape of a tail surface gives, and that of the solids which have it. The
/// solids of a shell fill the airfoil. Under film, only the sheeting has a shape that is as
/// simple, its area times its thickness, around the nose by half a turn.
fn volumes(brief: &Brief, own: &SurfaceParts, size: Surface<f64>) -> [f64; 2] {
    let property = |name| brief.properties.get(name).unwrap();
    let chord = size.root_chord;
    let airfoil = Airfoil::generic();
    let rear = match brief.style.tail {
        TailStyle::Film => property("practice.wood_sheeting_coverage"),
        TailStyle::Shell => 1.0,
    };
    let at = |i: u32| {
        let x = 0.5 * rear * (1.0 - (PI * f64::from(i) / 200.0).cos());
        (x, airfoil.sides(x, 0.0, size.thickness_ratio))
    };
    let pieces = || (0..200).map(|i| (at(i), at(i + 1)));
    let section = match brief.style.tail {
        TailStyle::Film => {
            let thickness = property("practice.wood_sheeting");
            let around: f64 = pieces()
                .flat_map(|((x, from), (next, to))| {
                    [0, 1].map(|side| (next - x).hypot(to[side] - from[side]))
                })
                .sum();
            thickness * (around * chord - 0.5 * PI * thickness)
        }
        TailStyle::Shell => {
            let inside: f64 = pieces()
                .map(|((x, [a, b]), (next, [c, d]))| 0.5 * (next - x) * (a - b + c - d))
                .sum();
            // A trailing edge thinner than 0.5 mm grows to that, evenly from the nose.
            let [upper, lower] = airfoil.sides(1.0, 0.0, size.thickness_ratio);
            let lacking = (0.0005 - (upper - lower) * chord).max(0.0);
            inside * chord * chord + 0.5 * lacking * chord
        }
    };
    let shaped = own
        .parts
        .iter()
        .filter(|part| brief.style.tail == TailStyle::Shell || part.line.ends_with(" sheeting"));
    [shaped.map(|part| part.volume).sum(), size.span * section]
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn varied_tails_give_closed_solids_or_a_reason() {
    for style in TAILS {
        for shape in SHAPES {
            let mut brief = brief();
            brief.style.tail = style;
            let indices: Vec<u32> = (0..100).collect();
            let built = in_parallel(&indices, |&index| {
                let aircraft = varied(&brief, shape, index);
                let tail = &aircraft.design.tail;
                let surfaces = match SurfaceParts::tail(&brief, &aircraft) {
                    Ok(surfaces) => surfaces,
                    Err(error) => {
                        println!("{style:?} {shape:?} {index}: {error}");
                        assert!(matches!(error, PartsError::DoesNotFit { .. }));
                        return false;
                    }
                };
                let sizes = [Some(tail.surface), tail.fin];
                assert_eq!(surfaces.len(), sizes.iter().flatten().count());
                for (own, size) in surfaces.iter().zip(sizes.into_iter().flatten()) {
                    assert_closed(&own.step(), own.parts.len());
                    assert!(own.parts.iter().all(|part| part.volume > 0.0));
                    let [found, expected] = volumes(&brief, own, size);
                    let ratio = found / expected;
                    assert!((ratio - 1.0).abs() < 0.01, "{index} {ratio}");
                }
                true
            });
            let count = built.iter().filter(|built| **built).count();
            println!("{style:?} {shape:?}: {count} of 100");
            assert!(count >= 95, "{style:?} {shape:?} {count}");
        }
    }
}

#[test]
fn the_tail_sits_where_the_design_has_it() {
    for shape in SHAPES {
        let brief = brief();
        let aircraft = varied(&brief, shape, 0);
        let (wing, tail) = (&aircraft.design.wing, &aircraft.design.tail);
        let surfaces = SurfaceParts::tail(&brief, &aircraft).unwrap();
        let x = wing.x + tail.arm;
        for part in surfaces.iter().flat_map(|own| &own.parts) {
            let [aft, right, up] = part.centre;
            let chord = tail.surface.root_chord;
            assert!(aft > x - 0.25 * chord && aft < x + 0.75 * chord, "{aft}");
            if part.line.starts_with("vertical tail") {
                let height = tail.fin.unwrap().span;
                let thickness = 0.1 * tail.fin.unwrap().root_chord;
                assert!(right.abs() < thickness, "{} {right}", part.name);
                let above = up - tail.height;
                assert!(
                    above > 0.0 && above < height + 0.1 * chord,
                    "{} {up}",
                    part.name
                );
            } else {
                // Each half rises from the root by its dihedral.
                let above = up - tail.height - right.abs() * tail.dihedral.tan();
                assert!(above.abs() < 0.1 * chord, "{} {above}", part.name);
                let left = part.name.contains(" left ");
                assert!(!left || right < 0.0, "{} {right}", part.name);
            }
        }
    }
}

/// The spar carries its load, and each skin has the size of its surface. The web of a spar is a
/// little deeper than the mass list counts.
#[test]
fn a_tail_weighs_what_its_loads_ask_for() {
    for style in TAILS {
        for shape in SHAPES {
            let mut brief = brief();
            brief.style.tail = style;
            let skin = match style {
                TailStyle::Film => "sheeting",
                TailStyle::Shell => "skin",
            };
            for index in 0..8 {
                let aircraft = varied(&brief, shape, index);
                for own in SurfaceParts::tail(&brief, &aircraft).unwrap() {
                    let masses = own.masses();
                    for (part, most) in [("spar", 1.17), (skin, 1.03)] {
                        let line = format!("{} {part}", own.name);
                        let mut items = aircraft.masses.items.iter();
                        let listed = items.find(|item| item.name.0 == line).unwrap().mass;
                        let ratio = masses[&*line] / listed;
                        assert!(ratio > 0.97 && ratio < most, "{index} {line} {ratio}");
                    }
                }
            }
        }
    }
}

/// The right half of a V tail stays on the right, and touches the left half.
#[test]
fn the_halves_of_a_vee_tail_only_touch() {
    let brief = brief();
    for index in 0..8 {
        let aircraft = varied(&brief, TailShape::Vee, index);
        let surfaces = SurfaceParts::tail(&brief, &aircraft).unwrap();
        let nearest = surfaces[0].parts.iter().filter_map(|part| {
            let points = part.solid.0.iter().flat_map(|section| {
                let edges = section.loops.iter().flatten().flat_map(|edge| &edge.0);
                edges.map(|&[x, z]| part.frame.point([x, section.y, z])[1])
            });
            (part.name.contains(" right ")).then(|| points.fold(f64::MAX, f64::min))
        });
        let nearest = nearest.fold(f64::MAX, f64::min);
        assert!(nearest.abs() < 2e-4, "{index} {nearest}");
    }
}

#[test]
fn a_tail_that_is_too_small_for_its_ribs_is_an_error() {
    let mut brief = brief();
    brief.style.tail = TailStyle::Film;
    let mut design = varied(&brief, TailShape::Conventional, 0).unknowns;
    design.tail_span = 0.15;
    let aircraft = evaluate(&brief, Concept::default(), &models(), &design).unwrap();
    let error = SurfaceParts::tail(&brief, &aircraft).unwrap_err();
    assert_eq!(
        error.to_string(),
        "the rib of the horizontal tail does not fit 0.000 m from the root"
    );
}
