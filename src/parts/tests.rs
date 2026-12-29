use std::collections::HashMap;

use super::*;
use crate::design::Lift;
use crate::fixtures::{brief, models};
use crate::parallel::in_parallel;
use crate::sizing::size;

fn in_style(wing: WingStyle) -> Brief {
    let mut brief = brief();
    brief.style.wing = wing;
    brief
}

/// Total mass of the lines of the aircraft that have parts.
fn listed(built: &Built) -> f64 {
    let masses = built.wing.masses();
    let items = built.aircraft.masses.items.iter();
    items
        .filter(|item| masses.contains_key(&*item.name.0))
        .map(|item| item.mass)
        .sum()
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn an_aircraft_with_real_parts_still_flies_the_mission() {
    let (concept, models) = (Concept::default(), models());
    let styles = [
        WingStyle::WoodRibs,
        WingStyle::CarbonSparRibs,
        WingStyle::Shell,
    ];
    let built = in_parallel(&styles, |style| {
        let brief = in_style(*style);
        let Outcome::Solved(ideal) = size(&brief, concept, &models, 1).unwrap() else {
            panic!("no aircraft")
        };
        let built = build(&brief, concept, &models, &ideal, 6).unwrap();
        (ideal, built)
    });
    for (style, (ideal, built)) in styles.iter().zip(&built) {
        let mass = built.aircraft.masses.total();
        println!("{style:?} {:.4} {mass:.4}", ideal.masses.total());
        assert!((mass / ideal.masses.total() - 1.0).abs() < 0.005);
        for requirement in &built.aircraft.requirements {
            assert!(requirement.excess < 1e-6, "{requirement:?}");
        }
        let parts: f64 = built.wing.masses().values().sum();
        assert!((parts - listed(built)).abs() < 1e-3 * mass);
        let sheets = built.aircraft.unknowns.wing_skin / style.skin_step();
        assert!((sheets - sheets.round()).abs() < 1e-6, "{sheets}");
        for (cap, needed) in built
            .wing
            .caps
            .iter()
            .zip(built.aircraft.wing_flex.spar.iter().step_by(10))
        {
            assert!(cap.width * cap.height > 0.999 * needed.cap_area);
        }
        assert_closed(&built.wing);
    }
    assert_eq!(built[2].1.wing.ribs, 0);
    let ribs = &built[0].1.wing;
    assert!(ribs.ribs % 2 == 1 && ribs.rib_spacing.unwrap() <= 0.075);
}

/// Every edge in the file belongs to two faces, which pass it in opposite directions.
fn assert_closed(wing: &WingParts) {
    let step = wing.step();
    assert_eq!(
        step.matches("MANIFOLD_SOLID_BREP").count(),
        wing.parts.len()
    );
    let mut uses: HashMap<&str, [usize; 2]> = HashMap::new();
    for line in step.lines() {
        if let Some((_, edge)) = line.split_once("ORIENTED_EDGE('',*,*,") {
            let (edge, forward) = edge.split_once(',').unwrap();
            uses.entry(edge).or_default()[usize::from(forward.starts_with(".T."))] += 1;
        }
    }
    assert_eq!(uses.len(), step.matches("EDGE_CURVE(").count());
    assert!(uses.values().all(|uses| *uses == [1, 1]));
}

#[test]
fn a_spar_that_is_too_thick_for_the_wing_is_an_error() {
    let (brief, models) = (in_style(WingStyle::WoodRibs), models());
    let mut design = Unknowns::of(&brief, Lift::Plain)
        .map(|variable| 0.5 * (variable.usual.0 + variable.usual.1));
    (design.wing_span, design.wing_chord, design.wing_thickness) = (4.5, 0.2, 0.09);
    let aircraft = evaluate(&brief, Concept::default(), &models, &design).unwrap();
    let error = WingParts::new(&brief, &aircraft).unwrap_err();
    assert_eq!(
        error,
        PartsError::DoesNotFit {
            part: "spar",
            distance: 0.0
        }
    );
}
