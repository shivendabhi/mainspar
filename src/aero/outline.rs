//! Reads the outline of an airfoil, and refuses one that is not an airfoil.

use bora::{KulfanParameters, Point2, fit_kulfan_parameters, normalize_coordinates};

use crate::aero::AeroError;
use crate::aero::airfoil::{Airfoil, middle_and_half};

impl Airfoil {
    /// One airfoil from the text of a coordinate file, as the collections of the University of
    /// Illinois and others have them.
    ///
    /// The first line that is not a point is the name. The points go around the outline. After a
    /// line with the number of points on each side, they go along one side from the front, and then
    /// along the other.
    pub fn from_dat(text: &str) -> Result<Self, AeroError> {
        let (name, outline) = parse_dat(text)?;
        Self::from_outline(&name, &outline)
    }
}

/// The name and the points in a coordinate file.
pub fn parse_dat(text: &str) -> Result<(String, Vec<Point2>), AeroError> {
    let name = text
        .trim_start_matches('\u{feff}')
        .lines()
        .map(str::trim)
        .find(|line| !line.is_empty() && bora::parse_dat(line).is_err())
        .unwrap_or("unnamed airfoil");
    let mut points = bora::parse_dat(text).map_err(|_| AeroError::Outline {
        name: name.to_owned(),
        reason: "has no points".to_owned(),
    })?;
    let [upper, lower] = points[0];
    if upper.min(lower) >= 2.0 && upper + lower == (points.len() - 1) as f64 {
        points.remove(0);
        points[..upper as usize].reverse();
    }
    Ok((name.to_owned(), points))
}

/// The smooth curves of an outline, or what is wrong with it. The points go around it in either
/// direction from the trailing edge.
pub(super) fn fit(outline: &[Point2]) -> Result<KulfanParameters, String> {
    const FEWEST: usize = 20;
    /// Of the chord. The thickest trailing edges of published airfoils have about 1%.
    const WIDEST_GAP: f64 = 0.03;
    /// Of the chord. Published airfoils stay within 0.3%.
    const FARTHEST: f64 = 0.005;
    /// Of the chord. An airfoil that bends both ways can dip this far below the chord line.
    const DEEPEST_DIP: f64 = 0.005;
    /// Of the chord. The points of a symmetric airfoil can be this far off.
    const NO_CAMBER: f64 = 0.001;
    if outline.len() < FEWEST {
        return Err(format!("has {} points, and needs {FEWEST}", outline.len()));
    }
    if !outline.iter().flatten().all(|value| value.is_finite()) {
        return Err("has a point that is not a number".to_owned());
    }
    let mut points = normalize_coordinates(outline)
        .map_err(|error| error.to_string())?
        .coordinates;
    let last = points.len() - 1;
    let gap = (points[0][1] - points[last][1]).abs();
    if gap > WIDEST_GAP || (points[0][0] - points[last][0]).abs() > WIDEST_GAP {
        return Err("does not start and end at the trailing edge".to_owned());
    }
    // Twice the area, which is below zero for an outline that goes over the bottom first.
    let area: f64 = (points.windows(2))
        .map(|pair| pair[0][0] * pair[1][1] - pair[1][0] * pair[0][1])
        .sum();
    if area < 0.0 {
        points.reverse();
    }
    let nose = (0..=last)
        .min_by(|&a, &b| points[a][0].total_cmp(&points[b][0]))
        .expect("an outline has points");
    // Kulfan's formula has no value in front of the nose or behind the trailing edge.
    for point in &mut points {
        point[0] = point[0].clamp(0.0, 1.0);
    }
    let kulfan = fit_kulfan_parameters(&points).map_err(|error| error.to_string())?;
    if (1..100).any(|i| middle_and_half(&kulfan, f64::from(i) / 100.0)[1] <= 0.0) {
        return Err("has an upper side that crosses the lower side".to_owned());
    }
    let middle = |i: u32| middle_and_half(&kulfan, f64::from(i) / 100.0)[0];
    let (lowest, highest) = (1..100).map(middle).fold((0.0, 0.0), |(low, high), y| {
        (f64::min(low, y), f64::max(high, y))
    });
    let deepest = if highest < NO_CAMBER {
        NO_CAMBER
    } else {
        highest.max(DEEPEST_DIP)
    };
    if -lowest > deepest {
        return Err("is upside down".to_owned());
    }
    for (index, point) in points.iter().enumerate() {
        let side = if index <= nose { 1.0 } else { -1.0 };
        let miss = distance(point, |x| {
            let [middle, half] = middle_and_half(&kulfan, x);
            middle + side * half
        });
        if miss > FARTHEST {
            return Err(format!(
                "is not smooth. A point at {:.0}% of the chord is {:.1}% of the chord away from \
                 the curve through the others",
                100.0 * point[0],
                100.0 * miss
            ));
        }
    }
    Ok(kulfan)
}

/// From a point to a curve that passes close to it. The curve is steep at the nose, so the nearest
/// place is not the one above or below the point.
fn distance([x, y]: &Point2, curve: impl Fn(f64) -> f64) -> f64 {
    const STEP: f64 = 5e-4;
    (-20..=20)
        .map(|step| (x + f64::from(step) * STEP).clamp(0.0, 1.0))
        .map(|near| (near - x).hypot(curve(near) - y))
        .fold(f64::INFINITY, f64::min)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fixtures::{outline, two_parabolas};

    /// NACA 4412 in the order of the Selig files: from the trailing edge over the top.
    fn naca_4412() -> Vec<Point2> {
        outline(40, 0.12, two_parabolas(0.04, 0.4))
    }

    fn text(points: &[Point2]) -> String {
        let lines = points.iter().map(|[x, y]| format!("  {x:.6} {y:.6}\n"));
        format!("NACA 4412\n{}", lines.collect::<String>())
    }

    #[track_caller]
    fn assert_is_naca_4412(text: &str) {
        let airfoil = Airfoil::from_dat(text).unwrap();
        assert_eq!(airfoil.name(), "NACA 4412");
        let [camber, thickness] = airfoil.proportions().unwrap();
        assert!((camber - 0.04).abs() < 2e-4, "{camber}");
        assert!((thickness - 0.12).abs() < 2e-4, "{thickness}");
    }

    #[test]
    fn every_layout_gives_the_same_airfoil() {
        let points = naca_4412();
        assert_is_naca_4412(&text(&points));
        let reversed: Vec<_> = points.iter().rev().copied().collect();
        assert_is_naca_4412(&text(&reversed));
        // In percent of the chord, and turned by 2 degrees.
        let (sin, cos) = 2_f64.to_radians().sin_cos();
        let turned: Vec<_> = points
            .iter()
            .map(|[x, y]| [100.0 * (x * cos - y * sin), 100.0 * (x * sin + y * cos)])
            .collect();
        assert_is_naca_4412(&text(&turned));
        // Each side from the front, after the number of points on both.
        let mut sides = vec![[41.0, 41.0]];
        sides.extend(points[..=40].iter().rev());
        sides.extend(&points[40..]);
        assert_is_naca_4412(&text(&sides));
    }

    #[test]
    fn a_broken_outline_says_what_is_wrong() {
        let points = naca_4412();
        let mut moved = points.clone();
        moved[20][1] += 0.02;
        let mut shuffled = points.clone();
        shuffled.swap(5, 60);
        let mut crossed = points.clone();
        for point in &mut crossed {
            if point[0] > 0.6 {
                point[1] = -point[1];
            }
        }
        let mut endless = points.clone();
        endless[3][1] = f64::NAN;
        for (broken, expected) in [
            (points[..10].to_vec(), "has 10 points"),
            (points[..60].to_vec(), "does not start and end"),
            (moved, "is not smooth. A point at 50%"),
            (shuffled, "is not smooth"),
            (crossed, "crosses"),
            (endless, "not a number"),
        ] {
            let error = Airfoil::from_outline("a", &broken).unwrap_err().to_string();
            assert!(error.contains(expected), "{error}");
        }
        let error = Airfoil::from_dat("only a name").unwrap_err();
        assert!(error.to_string().contains("has no points"), "{error}");
        let upside_down: Vec<_> = points.iter().map(|[x, y]| [*x, -y]).collect();
        let error = Airfoil::from_outline("a", &upside_down).unwrap_err();
        assert!(error.to_string().contains("upside down"), "{error}");
        // With so little camber, the lift is wrong only a little. The user still has to know.
        let slightly = outline(40, 0.12, two_parabolas(-0.004, 0.4));
        let error = Airfoil::from_outline("a", &slightly).unwrap_err();
        assert!(error.to_string().contains("upside down"), "{error}");
    }

    #[test]
    fn a_name_can_be_a_number_and_a_point_is_not_a_count() {
        let points = "100 0\n50 6\n0 0\n".to_owned() + &"50 -6\n".repeat(98);
        let (name, points) = parse_dat(&format!("\u{feff}4412\n{points}")).unwrap();
        assert_eq!(name, "4412");
        assert_eq!((points.len(), points[0]), (101, [100.0, 0.0]));
    }
}
