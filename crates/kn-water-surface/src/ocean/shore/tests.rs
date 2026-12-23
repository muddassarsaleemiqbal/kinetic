//! Waves on a slant against Snell's law and Komar's current.

use kn_math::det;
use kn_units::{Meters, Radians, Seconds};

use super::super::shoal::{breaking_depth, shoaled};
use super::super::{Mean, Ocean};
use super::{Bed, RAYS, fan, profile, turn, turned};
use crate::spectrum::SeaState;
use crate::spectrum::tests::hydw_02_sea;

/// A wave 40° off the shore's way in deep water, where the depth is 0.05 of its length there and `tanh kd` is 0.531 0
/// (*Shore Protection Manual*, table C-1): by Snell it runs 19.95° off and is 0.902 8 of its height, by hand. Run back out
/// to sea it is the same wave.
#[test]
fn a_wave_turns_to_the_shore_by_snell() {
    let (sin, cos) = det::sin_cos(40_f64.to_radians());
    for out in [1.0, -1.0] {
        let t = turned(&[[out * cos, sin]; RAYS], [1.0, 0.0], 1.0 / 0.531);
        let by = (det::atan2(t.by[1], t.by[0]) * out).to_degrees();
        assert!((by + 40.0 - 19.95).abs() < 0.01 && (det::sqrt(t.energy) - 0.9028).abs() < 1e-4, "{by} {t:?}");
    }
}

/// The fan stands for the spread: a sea of `s` = 10 has its mean cosine off the heading `s / (s + 1)`.
#[test]
fn a_fan_is_as_wide_as_the_sea() {
    let mean = fan(0.0, 10.0).iter().map(|[x, _]| x).sum::<f64>() / 9.0;
    assert!((mean - 10.0 / 11.0).abs() < 0.015, "{mean}");
}

/// A swell of one wave, 10 s long, 1.26 m high and meeting a beach at 30° in deep water. Solved apart from this code it
/// breaks 2.045 m deep, 8.13° off, and drives 0.545 m/s half way across the surf by Komar. Three breaking depths deep there
/// is next to no current; straight in there is none, and from the other side it runs the other way. A sea along the shore
/// still breaks on it, lower, and is no more than itself out deep.
#[test]
fn a_slanting_sea_drives_a_current_along_the_beach() {
    let frame = |degrees: f64, x: f64| {
        let (sin, cos) = det::sin_cos(degrees.to_radians());
        let wave = Mean { omega: 0.628, variance: 0.1, heading: [cos, sin], fan: [[cos, sin]; RAYS], depth: None };
        let means = [wave, Mean::default()];
        let bed = |depth: f64| Bed { depth: Meters::new(depth), rises: [0.05, 0.0] };
        let over = |depth: f64| shoaled(&means, breaking_depth(&means), &bed(depth));
        // Down to where the water with the set-up in it is `x` breaking depths deep.
        let deep = (0..40).fold(x * 2.045, |d, _| x * 2.045 - over(d).setup);
        let s = over(deep);
        let rolls = turn([cos, sin], s.bands[0].by);
        s.drift.z - s.drift.x * rolls[1] / rolls[0]
    };
    assert!((frame(30.0, 0.5) / 0.545 - 1.0).abs() < 0.005, "{}", frame(30.0, 0.5));
    assert!(frame(30.0, 3.0) < 0.02 && frame(0.0, 0.5).abs() < 1e-12);
    assert!((frame(-30.0, 0.5) + frame(30.0, 0.5)).abs() < 1e-12);
    let sea = SeaState { heading: Radians::new(core::f64::consts::FRAC_PI_2), ..hydw_02_sea() };
    let ocean = Ocean::new(5, &sea, None).frame(Seconds::new(20.0));
    let high = |depth: f64, rises: [f64; 2]| ocean.height(Bed { depth: Meters::new(depth), rises }).value();
    assert!((high(500.0, [0.05, 0.0]) / high(500.0, [0.0; 2]) - 1.0).abs() < 1e-9);
    let less = high(6.0, [0.05, 0.0]) / high(6.0, [0.0; 2]);
    assert!((0.4..0.8).contains(&less), "{less}");
}

/// Longuet-Higgins's profile: nothing at the shore, whole and smooth across the breakers, 0.429 half way in by hand.
#[test]
fn the_current_is_mixed_across_the_surf() {
    assert!(profile(0.0) == 0.0 && (profile(0.5) - 0.4286).abs() < 1e-3);
    let (inside, outside) = (profile(1.0 - 1e-6), profile(1.0 + 1e-6));
    assert!((inside - outside).abs() < 1e-5 && (inside - 0.258).abs() < 1e-3);
}
