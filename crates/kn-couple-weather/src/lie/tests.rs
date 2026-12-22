//! A ridge, a scarp, a slope and a lee, by hand.

use super::*;

const EAST: DVec3 = DVec3::X;

/// A ridge 40 m high whose height has halved 100 m from its crest, `40 / (1 + (x/100)²)` (the Witch of Agnesi).
fn ridge(x: f64, _: f64) -> f64 {
    40.0 / (1.0 + (x / 100.0) * (x / 100.0))
}

/// On its crest 300 m of reach finds 36 of its 40 m, half of them gone 91 m upwind: `Φ` = 0.396, and 10 m up the wind is `1 + 2 · 0.396 · e^(−30/91)` = 1.57
/// of itself, where Taylor and Lee's own 40 m over 100 m give 1.59.
#[test]
fn the_wind_speeds_up_over_a_ridge() {
    let top = Lie::of(ridge, DVec3::ZERO, EAST * 8.0).shape;
    assert!((top.hill - 0.396).abs() < 0.01 && (top.half_length.value() - 91.0).abs() < 1.5, "{top:?}");
    let factor = top.factor(Meters::new(10.0));
    assert!((factor - 1.57).abs() < 0.01 && top.slope.abs() < 1e-12 && top.lee_rise.value() == 0.0, "{factor} {top:?}");
    // A scarp that stays high gives four tenths of that.
    let scarp = Lie::of(|x, z| if x > 0.0 { 40.0 } else { ridge(x, z) }, DVec3::ZERO, EAST).shape;
    assert!((scarp.hill / top.hill - 0.4).abs() < 0.01, "{scarp:?}");
}

/// Half-way up it the ground climbs at `40 · 2 / (4 · 100)` = 0.2 along the wind and sinks as fast on the far side; neither is a crest, and 50 m behind a 20 m
/// cliff the wind is `1 − 0.75 e^(−50/70) (1 − 2/26)` = 0.66 of itself at 2 m.
#[test]
fn slopes_lift_it_and_rises_shelter_from_it() {
    let at = |x: f64| Lie::of(ridge, DVec3::new(x, 0.0, 0.0), EAST).shape;
    let (up, down) = (at(-100.0), at(100.0));
    assert!((up.slope - 0.2).abs() < 0.01 && (down.slope + 0.2).abs() < 0.01, "{up:?} {down:?}");
    assert!(up.hill == 0.0 && down.hill == 0.0);
    let cliff = Lie::of(|x, _| if x < -39.0 { 20.0 } else { 0.0 }, DVec3::ZERO, EAST).shape;
    let factor = cliff.factor(Meters::new(2.0));
    // Read 50 m upwind, the first place it stands.
    assert!((cliff.lee_rise.value(), cliff.lee_distance.value()) == (20.0, 50.0), "{cliff:?}");
    assert!((factor - 0.66).abs() < 0.01, "{factor}");
}
