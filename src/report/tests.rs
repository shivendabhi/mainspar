//! Checks of the page. Run them with `cargo test --release`.

use super::*;
use crate::design::Motors;
use crate::study::compare;
use crate::study::tests::{brief, entry, models};

/// The page without the text of any element that starts with `open` and ends with `close`.
fn without(page: &str, open: &str, close: &str) -> String {
    let mut parts = page.split(open);
    let mut kept = parts.next().unwrap().to_owned();
    for part in parts {
        kept.push_str(part.split_once(close).expect("every element closes").1);
    }
    kept
}

/// What a reader sees that is neither a figure, a name or source, nor in a chart.
fn bare_text(page: &str) -> String {
    let page = without(page, "<style>", "</style>");
    let page = without(&page, "<svg", "</svg>");
    let page = without(&page, "<span class=\"figure\"", "</small></span>");
    let page = without(&page, "<span class=\"name\">", "</span>");
    let page = without(&page, "<span class=\"source\">", "</span>");
    without(&page, "<", ">")
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn every_number_has_a_basis_and_the_hand_checks_agree_with_the_models() {
    let (mut brief, models) = (brief(), models());
    brief.rules.static_margin = 0.06;
    let entries = [
        entry("plain <1>", Lift::Plain, Motors::One),
        entry("flaps 2", Lift::Flapped, Motors::Two),
    ];
    let study = compare(&brief, &entries, &models, 4).unwrap();
    let page = html(&brief, &study, &models).unwrap();

    // What a range and a cost mean, and two numbers inside formulas.
    let text = bare_text(&page)
        .replace("90% range", "")
        .replace("1% larger", "")
        .replace("(1 - r)", "")
        .replace("/ 3600", "");
    if let Some(place) = text.find(|c: char| c.is_ascii_digit()) {
        let before: String = text[..place].chars().rev().take(40).collect();
        let before: String = before.chars().rev().collect();
        let after: String = text[place..].chars().take(40).collect();
        panic!("a number without a basis: {before}[{after}]");
    }
    assert!(page.contains("plain &lt;1&gt;") && !page.contains("plain <1>"));
    assert!(!page.contains("NaN") && !page.contains("inf"));

    let page = Page {
        brief: &brief,
        study: &study,
        models: &models,
    };
    the_page_says_what_the_study_says(&page);
    let margin = NUMBERS
        .iter()
        .find(|number| number.name == "static margin")
        .unwrap();
    assert!(page.given(margin).to_string().contains(BRIEF));
    let gust = NUMBERS
        .iter()
        .find(|number| number.name == "gust speed")
        .unwrap();
    assert!(page.given(gust).to_string().contains(DEFAULT_RULE));

    let energy = models
        .power
        .constants()
        .get("battery.energy_per_mass")
        .unwrap();
    for contender in &study.ranked {
        let checks = checks::checks(&brief, contender, Figure::calculated(energy, "Wh/kg"));
        let demands = [
            "stall speed",
            "climb rate",
            "battery energy",
            "takeoff mass adds up",
        ];
        for (check, demand) in checks.iter().zip(demands) {
            let requirements = &contender.aircraft.requirements;
            let model = requirements
                .iter()
                .find(|r| r.name == demand)
                .unwrap()
                .excess;
            println!(
                "{} {}: by hand {:.5}, model {:.5}",
                contender.entry.name,
                check.title,
                check.margin(),
                -model
            );
            assert!(check.holds());
            assert!((check.margin() + model).abs() < 2e-3);
        }
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore = "too slow without optimization")]
fn a_mission_that_nothing_flies_still_gets_a_page() {
    let (mut brief, models) = (brief(), models());
    brief.mission.distance = 5e6;
    brief.mission.time_limit = 1e5;
    let entries = [entry("plain", Lift::Plain, Motors::One)];
    let study = compare(&brief, &entries, &models, 2).unwrap();
    let page = html(&brief, &study, &models).unwrap();
    assert!(page.contains("No concept flies this mission"));
    assert!(page.contains("battery energy"));
}

/// The cells of the row that starts with `name`, in the first table of `html` that has one.
fn row<'a>(html: &'a str, name: &str) -> Vec<&'a str> {
    let rows = html
        .split("<tr>")
        .map(|row| row.split("</tr>").next().unwrap());
    let cells = |row: &'a str| -> Vec<&'a str> {
        let cells = row.split("<td").skip(1);
        cells
            .map(|cell| cell.split_once('>').unwrap().1.trim_end_matches("</td>"))
            .collect()
    };
    rows.map(cells)
        .find(|cells| cells.first().is_some_and(|first| first.contains(name)))
        .unwrap_or_else(|| panic!("no row for {name}"))
}

fn the_page_says_what_the_study_says(page: &Page) {
    let study = page.study;
    let html = html(page.brief, study, page.models).unwrap();
    let curves = html.matches("<polyline").count();
    assert_eq!(curves, 3 * study.ranked.len(), "curves");

    // The first two columns are the requirement and its value.
    let costs = page.requirements();
    for (place, contender) in study.ranked.iter().enumerate() {
        let all = contender.costs.as_ref().unwrap();
        let cost = all.iter().find(|cost| cost.name == "distance").unwrap();
        let printed = format!(">{:.4} kg<", cost.per_unit * cost.value * 0.01);
        let cell = row(&costs, "distance")[place + 2];
        assert!(cell.starts_with('+') && cell.contains(&printed), "{cell}");
    }

    // Room that is left is above zero.
    let limits = page.limits();
    assert!(limits.contains("<b>no room</b>") && !limits.contains(">-"));
    assert!(!limits.contains("adds up"));

    for contender in &study.ranked {
        let checks = checks::checks(page.brief, contender, Figure::calculated(1.0, "Wh/kg"));
        let shown: String = checks.iter().map(hand_check).collect();
        for given in ["highest stall speed", "climb rate", "distance d", "payload"] {
            let row = row(&shown, given).concat();
            assert!(row.contains("Source: your brief"), "{given}: {row}");
        }
        assert!(row(&shown, "air density").concat().contains("Calculated"));
        if contender.entry.concept.lift == Lift::Flapped {
            assert!(row(&shown, "flap servos").concat().contains("Estimate"));
        }
    }

    let mut study = study.clone();
    for (low, verdict) in [(-0.1, "Tie"), (0.1, "Heavier")] {
        study.ranked[1].behind = Estimate {
            value: 0.5,
            low,
            high: 1.0,
        };
        let page = Page {
            study: &study,
            ..*page
        };
        let answer = page.answer();
        assert_eq!(
            row(&answer, &study.ranked[1].entry.name.replace("<1>", ""))[5],
            verdict
        );
        let title = if verdict == "Tie" {
            "tie</h1>"
        } else {
            "wins</h1>"
        };
        assert!(answer.contains(title), "{answer}");
    }
    study.ranked.truncate(1);
    let alone = Page {
        study: &study,
        ..*page
    };
    assert!(alone.answer().contains("flies this mission</h1>"));
}

/// Away from the example the searches are harder.
#[test]
#[ignore = "timing needs a release build and an idle machine"]
fn a_report_takes_under_ten_seconds() {
    let models = models();
    let mut wood = brief();
    wood.style = Style {
        wing: WingStyle::WoodRibs,
        tail: TailStyle::Film,
        body: BodyStyle::WoodFrame,
        landing_gear: true,
    };
    let mut high = brief();
    high.mission.altitude = 3000.0;
    high.mission.temperature = 300.0;
    high.mission.distance = 118e3;
    let plain = entry("p1", Lift::Plain, Motors::One);
    let flaps = entry("f1", Lift::Flapped, Motors::One);
    let two = entry("f2", Lift::Flapped, Motors::Two);
    let mut slowest: f64 = 0.0;
    for (name, brief, entries) in [
        ("wood", wood, [plain, two.clone()]),
        ("high and far", high, [flaps, two]),
    ] {
        let study = compare(&brief, &entries, &models, 2).unwrap();
        let start = std::time::Instant::now();
        let trades = trades(&brief, &study, &models).unwrap();
        html(&brief, &study, &models).unwrap();
        // Both calls make the curves, which take nearly all of the time.
        let seconds = 0.5 * start.elapsed().as_secs_f64();
        println!("{name}: {seconds:.1} s");
        for trade in trades {
            println!("{} {:.3?}", trade.name, trade.curves);
        }
        slowest = slowest.max(seconds);
    }
    assert!(slowest < 10.0);
}
