//! The chart's picture and its ticks.

use super::raster::{Curve, SIZE, picture, reach, step, ticks};

/// The ticks are round numbers, at most five steps to the axis.
#[test]
fn ticks_are_round_and_few() {
    assert!((step(23.0) - 5.0).abs() < 1e-12 && (step(0.9) - 0.2).abs() < 1e-12 && (step(800.0) - 200.0).abs() < 1e-9);
    assert_eq!(ticks(10.0).len(), 6, "0, 2, 4, 6, 8 and 10");
}

/// A curve is drawn where its points lie: a level line at half the reach crosses the picture's middle row, and nothing
/// of it shows at its top.
#[test]
fn a_curve_is_drawn_where_its_points_lie() {
    let line = [[0.0, 5.0], [10.0, 5.0]];
    let [wide, high] = SIZE.map(usize::from);
    let pixels = picture(&[Curve { points: &line, rgb: [255, 0, 0], half: 1.0 }], [10.0, 10.0]);
    assert_eq!(pixels.len(), 4 * wide * high);
    let red = |row: usize| pixels[4 * (row * wide + wide / 2 + 7)];
    assert!(red(high / 2) > 100 && red(4) < 60, "{} and {}", red(high / 2), red(4));
    assert!((reach(&[&line])[0] - 10.0).abs() < 1e-12);
}
