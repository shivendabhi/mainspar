//! One page that shows which concept wins, why, and how to check it by hand.
//!
//! The page is a single HTML file without scripts. Every number on it shows whether it was
//! calculated, comes from a source, or is an estimate.

mod chart;
mod checks;
mod figure;

use crate::design::{Concept, Lift};
use crate::material::{Estimate, Properties, Property};
use crate::mission::Rules;
use crate::sizing::{BRIEF, Brief, Measure, Models, Requirement, SizingError};
use crate::structure::{BodyStyle, Style, TailStyle, WingStyle};
use crate::study::{Contender, Cost, Failure, NUMBERS, Number, Part, Study, Trade, trades};
use checks::Check;
use figure::{Figure, escaped};

const DEFAULT_RULE: &str = "default design rule, an assumption";

/// Returns the page as text. Sizing the designs again for the trade curves takes a few seconds.
pub fn html(brief: &Brief, study: &Study, models: &Models) -> Result<String, SizingError> {
    let trades = trades(brief, study, models)?;
    let page = Page {
        brief,
        study,
        models,
    };
    let sections = [
        page.answer(),
        page.failures(),
        page.concepts(),
        page.requirements(),
        page.limits(),
        trade_curves(&trades),
        page.hand_checks(),
        page.uncertainty(),
        page.other_inputs(),
    ];
    Ok(format!(
        "<!DOCTYPE html>\n<html lang=\"en\"><head><meta charset=\"utf-8\">\
         <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\
         <title>Aircraft comparison</title><style>{}</style></head><body>\n{}\n</body></html>\n",
        include_str!("style.css"),
        sections.concat()
    ))
}

struct Page<'a> {
    brief: &'a Brief,
    study: &'a Study,
    models: &'a Models,
}

impl Page<'_> {
    fn answer(&self) -> String {
        let ranked = &self.study.ranked;
        let title = match (self.study.winner(), ranked.first()) {
            (Some(winner), _) if self.is_alone() => {
                format!("{} flies this mission", name(winner))
            }
            (Some(winner), _) => format!("{} wins", name(winner)),
            (None, Some(_)) if self.study.is_tie() => "The lightest concepts tie".to_owned(),
            (None, Some(_)) => "This study has no clear winner".to_owned(),
            (None, None) => "No concept flies this mission".to_owned(),
        };
        let mut html = format!("<h1>{title}</h1><p>{}</p>", self.verdict());
        html += "<p class=\"quiet\">Each number has a small letter. <b>C</b> is calculated by \
                 the models. <b>S</b> comes from a source, such as your brief. <b>E</b> is an \
                 estimate with a range. Point at a number to see its source or range.</p>";
        if ranked.is_empty() {
            return html;
        }
        let rows: Vec<_> = ranked
            .iter()
            .map(|contender| (&*contender.entry.name, contender.mass))
            .collect();
        html += &format!("<div class=\"wide\">{}</div>", chart::ranges(&rows));
        html += &table(
            &[
                "Concept",
                ">Takeoff mass",
                ">90% range",
                ">Behind the lightest",
                ">90% range",
                "Verdict",
            ],
            ranked.iter().enumerate().map(|(place, contender)| {
                let mass = &contender.mass;
                let behind = &contender.behind;
                let mut row = vec![name(contender), kilograms(mass.value), mass_range(mass)];
                row.extend(if place == 0 {
                    [String::new(), String::new(), "Lowest mass".to_owned()]
                } else {
                    let verdict = if contender.ties() { "Tie" } else { "Heavier" };
                    [
                        kilograms(behind.value),
                        mass_range(behind),
                        verdict.to_owned(),
                    ]
                });
                row
            }),
        );
        html
    }

    /// Whether the study holds one concept, with nothing to compare it to.
    fn is_alone(&self) -> bool {
        self.study.ranked.len() + self.study.failed.len() == 1
    }

    fn verdict(&self) -> String {
        let Some((first, others)) = self.study.ranked.split_first() else {
            return "No aircraft of any concept meets every demand. The table below shows what \
                    is in the way."
                .to_owned();
        };
        let lightest = format!(
            "{} has the lowest takeoff mass, {}.",
            name(first),
            kilograms(first.mass.value)
        );
        if self.is_alone() {
            return format!(
                "{lightest} It is the only concept in this study, so nothing was compared."
            );
        }
        let tied: Vec<String> = others.iter().filter(|c| c.ties()).map(name).collect();
        let lead = if others.is_empty() {
            "No aircraft was found for the other concepts.".to_owned()
        } else if tied.is_empty() {
            "Its lead over every other concept that flies is larger than the uncertainty."
                .to_owned()
        } else {
            format!(
                "Its lead over these concepts is smaller than the uncertainty, so any of them \
                 may be lighter: {}.",
                tied.join("; ")
            )
        };
        let failed = self.study.failed.iter();
        let open: Vec<String> = failed
            .filter(|failure| !failure.is_certain())
            .map(|failure| user_text(&failure.entry.name))
            .collect();
        if open.is_empty() {
            return format!("{lightest} {lead}");
        }
        format!(
            "{lightest} {lead} These concepts did not fly the mission here but may fly it after \
             all, so the study cannot name a winner: {}.",
            open.join("; ")
        )
    }

    fn failures(&self) -> String {
        if self.study.failed.is_empty() {
            return String::new();
        }
        let rows = self.study.failed.iter().flat_map(|failure| {
            let Failure {
                entry,
                limiting,
                flies_with,
            } = failure;
            let name = user_text(&entry.name);
            if limiting.is_empty() {
                let reason = "No aircraft was found, even without the demands of the mission";
                let unknown = "not known".to_owned();
                return vec![vec![name, reason.to_owned(), String::new(), unknown]];
            }
            /// A concept that misses by little can fly with nearly any of them.
            const SHOWN: usize = 4;
            let mut flies = if flies_with.is_empty() {
                "no single input".to_owned()
            } else {
                flies_with[..flies_with.len().min(SHOWN)].join("; ")
            };
            if flies_with.len() > SHOWN {
                flies += "; and others";
            }
            let row = |demand: &Requirement<f64>| {
                vec![
                    name.clone(),
                    demand.name.to_owned(),
                    amount(demand, 1.0),
                    flies.clone(),
                ]
            };
            limiting.iter().map(row).collect()
        });
        format!(
            "<h2>Concepts that do not fly this mission</h2><p>Each line is a demand that the \
             closest aircraft misses, with every input at its best estimate. The last column \
             names the inputs that let the concept fly when one of them alone moves to an end \
             of its range.</p>{}",
            table(&["Concept", "In the way", ">Missed by", "Flies with"], rows)
        )
    }

    /// What the names of the concepts stand for, and how every aircraft is built.
    fn concepts(&self) -> String {
        let failed = self.study.failed.iter().map(|failure| &failure.entry);
        let entries = self.study.ranked.iter().map(|c| &c.entry).chain(failed);
        let rows = entries.map(|entry| {
            let mut row = vec![user_text(&entry.name)];
            row.extend(entry.concept.choices().map(|(_, choice)| choice.to_owned()));
            row
        });
        let mut headings = vec!["Concept"];
        headings.extend(Concept::default().choices().map(|(heading, _)| heading));
        let Style {
            wing,
            tail,
            body,
            landing_gear,
        } = self.brief.style;
        let wing = match wing {
            WingStyle::WoodRibs => "wood ribs and a wood spar under film",
            WingStyle::CarbonSparRibs => "wood ribs and a carbon spar under film",
            WingStyle::Shell => "a composite skin that carries load",
        };
        let tail = match tail {
            TailStyle::Film => "an open wood frame under film",
            TailStyle::Shell => "a composite skin",
        };
        let body = match body {
            BodyStyle::WoodFrame => "a wood frame under film",
            BodyStyle::Shell => "a composite shell",
        };
        let gear = if landing_gear { "have" } else { "have no" };
        format!(
            "<h2>What was compared</h2>{}<p>All of them are built the same way. The wing has \
             {wing}. The tail has {tail}. The body is {body}. They {gear} landing gear.</p>",
            table(&headings, rows)
        )
    }

    /// The numbers of the brief, and what each one costs.
    fn requirements(&self) -> String {
        let ranked = &self.study.ranked;
        let mut head = vec!["Requirement".to_owned(), ">Value".to_owned()];
        head.extend(ranked.iter().map(|c| format!(">{}", name(c))));
        let mut numbers: Vec<&Number> = NUMBERS.iter().collect();
        let lightest = ranked.first();
        numbers.sort_by(|a, b| {
            let size = |number: &Number| {
                lightest
                    .and_then(|contender| cost(contender, number))
                    .map_or(0.0, |cost| cost.per_percent().abs())
            };
            size(b).total_cmp(&size(a))
        });
        let rows = numbers.into_iter().map(|number| {
            let mut row = vec![number.name.to_owned(), self.given(number).to_string()];
            row.extend(ranked.iter().map(|contender| price(contender, number)));
            row
        });
        format!(
            "<h2>What you asked for, and what it costs</h2><p>A cost is the change of takeoff \
             mass when a requirement gets 1% larger and the design adapts. It holds for small \
             changes.</p>{}",
            table(&head, rows)
        )
    }

    fn given(&self, number: &Number) -> Figure {
        let value = number.read(self.brief);
        let is_rule = number.part == Part::Rules;
        let default = number.read(&Brief {
            rules: Rules::default(),
            ..self.brief.clone()
        });
        let source = if is_rule && value == default {
            DEFAULT_RULE
        } else {
            BRIEF
        };
        Figure::sourced(value, number.unit, source)
    }

    /// Which requirements control each design.
    fn limits(&self) -> String {
        let ranked = &self.study.ranked;
        let mut names: Vec<&str> = Vec::new();
        for requirement in ranked.iter().flat_map(|c| &c.aircraft.requirements) {
            if !requirement.is_balance() && !names.contains(&requirement.name) {
                names.push(requirement.name);
            }
        }
        if names.is_empty() {
            return String::new();
        }
        let of = |contender: &Contender, name: &str| {
            let mut all = contender.aircraft.requirements.iter();
            all.find(|requirement| requirement.name == name).copied()
        };
        let row = |name: &&str| {
            let mut row = vec![(*name).to_owned()];
            row.extend(ranked.iter().map(|contender| match of(contender, name) {
                None => "does not apply".to_owned(),
                Some(requirement) if requirement.is_tight() => "<b>no room</b>".to_owned(),
                Some(requirement) => amount(&requirement, -1.0),
            }));
            row
        };
        let (tight, loose): (Vec<&str>, Vec<&str>) = names.into_iter().partition(|name| {
            let mut found = ranked.iter().filter_map(|contender| of(contender, name));
            found.any(|requirement| requirement.is_tight())
        });
        let mut head = vec!["Requirement".to_owned()];
        head.extend(ranked.iter().map(|c| format!(">{}", name(c))));
        let mut html = format!(
            "<h2>What holds each design back</h2><p>A requirement with no room left controls \
             the design. The others show how much room is left.</p>{}\
             <details><summary>Requirements that control no design</summary>{}</details>",
            table(&head, tight.iter().map(row)),
            table(&head, loose.iter().map(row)),
        );
        let edges = ranked
            .iter()
            .filter(|contender| !contender.aircraft.at_model_limit.is_empty())
            .map(|c| vec![name(c), c.aircraft.at_model_limit.join(", ")]);
        html += "<h3>Dimensions at the edge of what the models cover</h3><p>A design could be \
                 lighter past these edges, but the models do not cover that.</p>";
        html += &table(&["Concept", "Dimensions"], edges);
        html
    }

    fn hand_checks(&self) -> String {
        let ranked = &self.study.ranked;
        if ranked.is_empty() {
            return String::new();
        }
        let constants = self.models.power.constants();
        let energy = constants
            .property("battery.energy_per_mass")
            .map(|property| Figure::estimated(property.estimate, "Wh/kg"))
            .expect("the power model reads this constant");
        let mut html = "<h2>Checks to redo by hand</h2><p>Each result follows from the numbers \
                        above it as they are printed. The models give the lift coefficient, \
                        drag, thrust, torque, and powers, so these checks do not test those.</p>"
            .to_owned();
        for (place, contender) in ranked.iter().enumerate() {
            let open = if place == 0 { " open" } else { "" };
            let checks = checks::checks(self.brief, contender, energy.clone());
            html += &format!(
                "<details{open}><summary>{}</summary>{}</details>",
                name(contender),
                checks.iter().map(hand_check).collect::<String>()
            );
        }
        html
    }

    /// The inputs that decide the order of the concepts.
    fn uncertainty(&self) -> String {
        /// Smaller inputs change nothing that a reader can see.
        const SHOWN: usize = 6;
        let mut html = String::new();
        for contender in self.study.ranked.iter().skip(1) {
            let rows = contender.drivers.iter().take(SHOWN).map(|driver| {
                let (low, high) = (driver.at_low, driver.at_high);
                let mut row = vec![escaped(&driver.input), gain(low), gain(high)];
                row.extend(match self.property(&driver.property) {
                    Some(Property {
                        estimate,
                        unit,
                        source,
                    }) => [
                        Figure::estimated(*estimate, "").to_string(),
                        range(estimate, source),
                        format!(
                            "<span class=\"source\">{}. {}</span>",
                            escaped(unit),
                            escaped(source)
                        ),
                    ],
                    None => [const { String::new() }; 3],
                });
                row
            });
            html += &format!(
                "<details open><summary>{}, against the lightest</summary>{}</details>",
                name(contender),
                table(
                    &[
                        "Input",
                        ">At its low end",
                        ">At its high end",
                        ">Best estimate",
                        ">90% range",
                        "Unit and source",
                    ],
                    rows
                )
            );
        }
        if html.is_empty() {
            return html;
        }
        format!(
            "<h2>What the order depends on</h2><p>Each input moves to both ends of its range, \
             and every design adapts. The columns show how much further the concept falls \
             behind the lightest one. Better data on the first inputs would do the most to \
             settle the order.</p>{html}"
        )
    }

    fn property(&self, name: &str) -> Option<&Property> {
        let sources: [&Properties; 3] = [
            &self.brief.properties,
            self.models.aerodynamics.constants(),
            self.models.power.constants(),
        ];
        sources.into_iter().find_map(|source| source.property(name))
    }

    /// The part of the brief that has no cost of its own.
    fn other_inputs(&self) -> String {
        let brief = self.brief;
        let given = |value, unit| Figure::sourced(value, unit, BRIEF).to_string();
        let calculated = |value, unit| Figure::calculated(value, unit).to_string();
        let air = brief.mission.air();
        let [length, width, height] = brief.mission.payload.size;
        let mut rows = vec![
            ("payload length", given(length, "m")),
            ("payload width", given(width, "m")),
            ("payload height", given(height, "m")),
            ("altitude", given(brief.mission.altitude, "m")),
            ("air temperature", given(brief.mission.temperature, "K")),
            ("air density", calculated(air.density, "kg/m³")),
            ("air viscosity", calculated(air.viscosity * 1e6, "µPa s")),
            ("mass of the avionics", given(brief.avionics.mass, "kg")),
            ("power of the avionics", given(brief.avionics.power, "W")),
            (
                "voltage of the full battery",
                given(brief.battery_voltage, "V"),
            ),
        ];
        let failed = self.study.failed.iter().map(|failure| &failure.entry);
        let mut entries = self.study.ranked.iter().map(|c| &c.entry).chain(failed);
        if entries.any(|entry| entry.concept.lift == Lift::Flapped) {
            rows.push((
                "mass of the flap servos",
                given(brief.avionics.flap_mass, "kg"),
            ));
        }
        let rows = rows
            .into_iter()
            .map(|(name, figure)| vec![name.to_owned(), figure]);
        format!("<h2>Other inputs</h2>{}", table(&["Input", ">Value"], rows))
    }
}

fn trade_curves(trades: &[Trade]) -> String {
    let masses = || {
        let curves = trades.iter().flat_map(|trade| &trade.curves);
        curves.flat_map(|curve| &curve.masses).flatten().copied()
    };
    let Some(first) = trades.first().filter(|_| masses().next().is_some()) else {
        return String::new();
    };
    // The charts share one scale, so that their slopes compare.
    let ends = (
        masses().fold(f64::INFINITY, f64::min),
        masses().fold(f64::NEG_INFINITY, f64::max),
    );
    let mut html = "<h2>How the mass changes with the mission</h2><p>Each point is a design \
                    sized again for that mission. The scale is takeoff mass in kg, and the dashed line \
                    is your brief.</p>\
                    <div class=\"legend\">"
        .to_owned();
    for (index, curve) in first.curves.iter().enumerate() {
        html += &format!(
            "<span><span class=\"key s{}\"></span>{}</span>",
            index + 1,
            user_text(&curve.concept)
        );
    }
    html += "</div><div class=\"charts\">";
    html.extend(trades.iter().map(|trade| chart::trade(trade, ends)));
    html += "</div><details><summary>The same as tables</summary>";
    for trade in trades {
        let mut head = vec![format!(">{}", trade.name)];
        let names = trade.curves.iter().map(|curve| user_text(&curve.concept));
        head.extend(names.map(|name| format!(">{name}")));
        let rows = trade.values.iter().enumerate().map(|(place, value)| {
            let share = value / trade.value * 100.0;
            let source = if *value == trade.value {
                BRIEF.to_owned()
            } else {
                format!("{share:.0}% of the number in {BRIEF}")
            };
            let figure = Figure::sourced(*value, trade.unit, &source);
            let mut row = vec![figure.to_string()];
            row.extend(trade.curves.iter().map(|curve| {
                curve.masses[place].map_or_else(|| "no aircraft".to_owned(), kilograms)
            }));
            row
        });
        html += &table(&head, rows);
    }
    html + "</details>"
}

fn hand_check(check: &Check) -> String {
    let mut rows: Vec<Vec<String>> = check
        .steps
        .iter()
        .map(|step| {
            vec![
                step.name.clone(),
                step.formula.to_owned(),
                step.figure.to_string(),
            ]
        })
        .collect();
    for (name, figure) in [&check.available, &check.needed] {
        rows.push(vec![
            format!("<b>{name}</b>"),
            String::new(),
            format!("<b>{figure}</b>"),
        ]);
    }
    let margin = Figure::calculated(check.margin().abs() * 100.0, "%").decimals(1);
    let verdict = if !check.holds() {
        format!("Not enough, by {margin}.")
    } else if check.margin() > checks::ROUNDING {
        format!("Enough, with {margin} to spare.")
    } else {
        "Just enough. The design has no room left here.".to_owned()
    };
    format!(
        "<h3>{}</h3>{}<p>{verdict}</p>",
        check.title,
        table(&["Quantity", "From", ">Value"], rows)
    )
}

fn cost<'a>(contender: &'a Contender, number: &Number) -> Option<&'a Cost> {
    let mut costs = contender.costs.iter().flatten();
    costs.find(|cost| cost.name == number.name)
}

fn price(contender: &Contender, number: &Number) -> String {
    if contender.costs.is_none() {
        return "not known".to_owned();
    }
    match cost(contender, number) {
        None => "none".to_owned(),
        // One percent of zero is nothing, so take a whole unit.
        Some(cost) if cost.value == 0.0 => {
            let figure = Figure::calculated(cost.per_unit, "kg");
            format!(
                "{figure} for each {}",
                if cost.unit.is_empty() {
                    "unit"
                } else {
                    cost.unit
                }
            )
        }
        Some(cost) => gain_with(cost.per_percent(), 4),
    }
}

/// How far a requirement is missed, or with a `sign` of -1 how much room is left.
fn amount(requirement: &Requirement<f64>, sign: f64) -> String {
    let value = requirement.excess * sign;
    let figure = match requirement.measure {
        Measure::Share => Figure::calculated(value * 100.0, "%").decimals(1),
        Measure::Metres => Figure::calculated(value, "m").decimals(3),
        Measure::Chords => Figure::calculated(value, "chords").decimals(3),
    };
    figure.to_string()
}

fn kilograms(mass: f64) -> String {
    Figure::calculated(mass, "kg").decimals(2).to_string()
}

fn gain(mass: f64) -> String {
    if mass.is_infinite() {
        return if mass > 0.0 {
            "cannot fly".to_owned()
        } else {
            "the lightest cannot fly".to_owned()
        };
    }
    gain_with(mass, 2)
}

/// A change of mass, with a plus sign when it goes up.
fn gain_with(mass: f64, decimals: usize) -> String {
    let figure = Figure::calculated(mass, "kg").decimals(decimals);
    if figure.value > 0.0 {
        format!("+{figure}")
    } else {
        figure.to_string()
    }
}

fn mass_range(estimate: &Estimate) -> String {
    let end = |value| Figure::calculated(value, "").decimals(2).to_string();
    match (estimate.low.is_finite(), estimate.high.is_finite()) {
        (true, true) => format!("{} to {}", end(estimate.low), end(estimate.high)),
        (true, false) => format!("{} and up", end(estimate.low)),
        (false, true) => format!("up to {}", end(estimate.high)),
        (false, false) => "no limits".to_owned(),
    }
}

/// The range of an input, which comes from the source of that input.
fn range(estimate: &Estimate, source: &str) -> String {
    let end = |value| Figure::sourced(value, "", source).to_string();
    format!("{} to {}", end(estimate.low), end(estimate.high))
}

fn name(contender: &Contender) -> String {
    user_text(&contender.entry.name)
}

/// Text that the user wrote. It may hold numbers, which have no basis.
fn user_text(text: &str) -> String {
    format!("<span class=\"name\">{}</span>", escaped(text))
}

/// Columns whose heading starts with `>` hold numbers, and align to the right.
fn table<H: AsRef<str>>(head: &[H], rows: impl IntoIterator<Item = Vec<String>>) -> String {
    let columns: Vec<(&str, &str)> = head
        .iter()
        .map(|heading| match heading.as_ref().strip_prefix('>') {
            Some(heading) => (" class=\"right\"", heading),
            None => ("", heading.as_ref()),
        })
        .collect();
    let headings: String = columns
        .iter()
        .map(|(class, heading)| format!("<th{class}>{heading}</th>"))
        .collect();
    let body: String = rows
        .into_iter()
        .map(|row| {
            let cells: String = row
                .iter()
                .zip(&columns)
                .map(|(cell, (class, _))| format!("<td{class}>{cell}</td>"))
                .collect();
            format!("<tr>{cells}</tr>")
        })
        .collect();
    format!(
        "<div class=\"scroll\"><table><thead><tr>{headings}</tr></thead>\
         <tbody>{body}</tbody></table></div>"
    )
}

#[cfg(test)]
mod tests;
