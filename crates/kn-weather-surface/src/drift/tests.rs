//! Hand figures at −10 °C: snow drifts over 9.43 − 1.8 + 0.33 = 7.96 m/s. There u*ₜ solves 0.4 × 7.96 / ln(163,440 /
//! u*²) = 0.3314 m/s, and at 15 m/s u* = 0.7532 m/s, so in air of 1.34 kg/m³ the hopping snow is 0.68 × 1.34 / 9.80665 ×
//! (0.3314 / 0.7532) × (0.5673 − 0.1098) = 18.70 g/(m·s). Liston and Sturm's fetch takes up 95 % of it in 500 m.

use super::*;

#[test]
fn hopping_snow_at_fifteen_metres_a_second() {
    let (air, density) = (Kelvin::new(263.15).unwrap(), KilogramsPerCubicMeter::new(1.34));
    let rate = |wind: f64| carried(MetersPerSecond::new(wind), air, density, Seconds::new(1.0)).value();
    assert!((threshold(air).value() - 7.96).abs() < 1e-9);
    assert!((friction(MetersPerSecond::new(15.0)).value() - 0.7532).abs() < 1e-4);
    assert!((rate(15.0) / 18.70e-3 - 1.0).abs() < 1e-3, "{}", rate(15.0));
    assert!(rate(7.9).abs() < f64::EPSILON && rate(8.0) > 0.0);
    assert!((taken_up(Meters::new(500.0)) - 0.9502).abs() < 1e-4);
}

/// At a person's eyes, 1.8 m up, in that 15 m/s: `z_r` is 0.0424 m, `z_r^−0.544` 5.584 and `1.8^−0.544` 0.726, so 0.8 exp(−1.546 × 4.858) = 4.39e-4 kg/m³
/// hangs in the air; its grains are 41 µm and hide 3 × 2 × 0.833 × 4.39e-4 / (4 × 917 × 4.11e-5) = 0.0145 of the light a metre: one sees 206 m. In 20 m/s it is 39 m,
/// and under the wind that drifts snow nothing hangs.
#[test]
fn a_blizzard_blinds() {
    let air = Kelvin::new(263.15).unwrap();
    let eyes = Meters::new(1.8);
    let sees = |wind: f64| 2.995_7 / veil(suspended(MetersPerSecond::new(wind), air, eyes), eyes).value();
    assert!((sees(15.0) - 206.0).abs() < 1.0 && (sees(20.0) - 39.4).abs() < 0.3, "{} and {} m", sees(15.0), sees(20.0));
    assert!(suspended(MetersPerSecond::new(7.9), air, eyes).value().abs() < f64::EPSILON);
}

/// The highway guide's own figures for a snow fence 1.2 m high and half open: a drift 33 heights back, 40 m, 1.3 m deep at its deepest,
/// holding 13.6 m³ for each metre of its length, which is 4.6 times what a fence half as high holds, as the guide's 2.2 power has it. A
/// seventh as much again lies upwind. A wall holds about two thirds of what the open fence does.
#[test]
fn a_fence_traps_the_drift_the_highway_guide_measured() {
    let fence = Fence::new(Meters::new(1.2), 0.5);
    let full = Fence { held: fence.capacity(), ..fence };
    println!(
        "{:.1} m3/m, {:.1} m back, {:.2} m deep",
        fence.capacity(),
        full.reach().value(),
        full.behind(Meters::new(0.0)).value()
    );
    assert!((fence.capacity() - 13.55).abs() < 0.05 && (full.reach().value() - 39.6).abs() < 0.1);
    assert!((full.behind(Meters::new(0.0)).value() - 1.32).abs() < 0.01);
    assert!(full.behind(Meters::new(39.6)).value().abs() < 1e-9);
    let half = Fence::new(Meters::new(0.6), 0.5);
    println!("{:.2} m3/m for the low one, {:.2} times", half.capacity(), fence.capacity() / half.capacity());
    assert!((fence.capacity() / half.capacity() - 4.59).abs() < 0.02);
    assert!(
        (full.ahead(Meters::new(0.0)).value() - 1.32).abs() < 0.01 && full.ahead(Meters::new(6.0)).value().abs() < 1e-9
    );
    let wall = Fence::new(Meters::new(1.2), 0.0);
    println!("{:.1} m3/m behind a wall", wall.capacity());
    assert!((wall.capacity() / fence.capacity() - 0.65).abs() < 1e-9);
    let airy = Fence::new(Meters::new(1.2), 0.9);
    assert!((airy.capacity() / fence.capacity() - 0.2).abs() < 1e-9);
}

/// A drift fills from nothing and then passes the snow on: 13.6 m³ of it a metre fill a 1.2 m fence, and everything after that blows over and
/// goes on down the wind. Half full, the drift is half as deep and reaches 28 m rather than 40.
#[test]
fn a_full_drift_lets_the_rest_blow_on() {
    let mut fence = Fence::new(Meters::new(1.2), 0.5);
    assert!(fence.filled().abs() < 1e-12 && fence.behind(Meters::new(1.0)).value().abs() < 1e-12);
    let over = fence.traps(0.5 * fence.capacity());
    println!(
        "{:.2} filled, {:.2} m deep, {:.1} m back, {over:.2} m3/m on",
        fence.filled(),
        fence.behind(Meters::new(0.0)).value(),
        fence.reach().value()
    );
    assert!(over.abs() < 1e-12 && (fence.filled() - 0.5).abs() < 1e-9);
    assert!((fence.behind(Meters::new(0.0)).value() - 0.66).abs() < 0.01 && (fence.reach().value() - 28.0).abs() < 0.1);
    let over = fence.traps(10.0);
    // 10 m3/m on a drift with 6.8 of room left leaves 3.2 to blow on.
    println!("{:.2} filled, {over:.2} m3/m blew on", fence.filled());
    assert!((fence.filled() - 1.0).abs() < 1e-9 && (over - 3.22).abs() < 0.05, "{over}");
    assert!((fence.traps(5.0) - 5.0).abs() < 1e-12);
}
