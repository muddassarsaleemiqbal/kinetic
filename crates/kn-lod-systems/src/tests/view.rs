//! LOD-17 (`lod-systems.md` §6): what a vehicle shows across LOD0 → LOD1 → LOD2 → LOD1 → LOD0.

use kn_math::{DQuat, DVec3};
use kn_units::Seconds;

use crate::{Keyframe, Track};

const R: f64 = 200.0;
const WHEEL: f64 = 0.38;

/// The vehicle's true state at `t`: 15 m/s ± 0.5 (`v = 15 + 0.5 sin 0.3t`) round a 200 m curve, `s = 15t +
/// (0.5/0.3)(1 − cos 0.3t)`.
fn truth(t: f64) -> Keyframe {
    let v = 15.0 + 0.5 * libm::sin(0.3 * t);
    let s = 15.0 * t + 0.5 / 0.3 * (1.0 - libm::cos(0.3 * t));
    let phi = s / R;
    Keyframe {
        at: Seconds::new(t),
        position: DVec3::new(R * libm::sin(phi), 0.0, R * (1.0 - libm::cos(phi))),
        velocity: DVec3::new(libm::cos(phi), 0.0, libm::sin(phi)) * v,
        rotation: DQuat::from_rotation_y(-phi),
        spin: DVec3::new(0.0, -v / R, 0.0),
        wheels: vec![(libm::fmod(s / WHEEL, core::f64::consts::TAU), v / WHEEL)],
    }
}

/// A minute past the camera: LOD0 (steps every master tick) to 10 s, LOD1 (every 4th) to 20 s, LOD2 (every 8th, on
/// phase 5) to 40 s, LOD1 to 50 s, LOD0 to the end, shown at 60 Hz from the steps taken by each frame. Every frame is
/// within 1 mm of the true position, 0.1 mrad of its heading and 0.01 rad of its wheel's angle, so no frame jumps by
/// more than LOD-17's 1 mm or 0.01 rad against the true motion, at a tier change or anywhere.
#[test]
fn a_vehicle_shows_no_jump_across_the_tiers() {
    let divisor = |tick: u64| match tick {
        t if t < 2_400 => (1, 0),
        t if t < 4_800 => (4, 0),
        t if t < 9_600 => (8, 5),
        t if t < 12_000 => (4, 0),
        _ => (1, 0),
    };
    let mut track = Track::default();
    let (mut worst, mut turn, mut wheel) = (0.0_f64, 0.0_f64, 0.0_f64);
    for tick in 0..=14_400u64 {
        let (d, phase) = divisor(tick);
        if tick % d == phase {
            track.push(truth(f64::from(u32::try_from(tick).unwrap()) / 240.0));
        }
        if tick % 4 == 0 {
            let t = f64::from(u32::try_from(tick).unwrap()) / 240.0;
            let (shown, real) = (track.at(Seconds::new(t)).unwrap(), truth(t));
            worst = worst.max((shown.position - real.position).length());
            turn = turn.max(shown.rotation.angle_between(real.rotation));
            let unwrapped = real.wheels[0].0
                + core::f64::consts::TAU * ((shown.wheels[0] - real.wheels[0].0) / core::f64::consts::TAU).round();
            wheel = wheel.max((shown.wheels[0] - unwrapped).abs());
        }
    }
    println!("worst {:.4} mm, {:.4} mrad, wheel {:.5} rad", worst * 1e3, turn * 1e3, wheel);
    assert!(worst <= 1e-3 && turn <= 1e-4 && wheel <= 0.01);
}
