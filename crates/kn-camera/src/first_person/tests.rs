//! PER-18 (a): the comfort clamps through a sprint, a fall and a rough cab, and Horizon Lock; PER-19 (c)'s camera:
//! the walking bob on screen within its clamp and no lag on a step-up.

use core::f64::consts::PI;

use kn_math::{DVec3, det};
use kn_person::Look;

use super::{Fall, FirstPerson, Frame, Settings};
use crate::vor::Tilt;

const DT: f64 = 1.0 / 60.0;
const DEG: f64 = PI / 180.0;

/// A deterministic rough signal in [−1, 1]: a few incommensurate sines.
fn rough(t: f64, seed: f64) -> f64 {
    (det::sin(2.0 * PI * 3.1 * t + seed)
        + det::sin(2.0 * PI * 7.7 * t + 2.0 * seed)
        + det::sin(2.0 * PI * 13.3 * t + 3.0 * seed))
        / 3.0
}

/// A sprint at 5.2 m/s: the head bobs 45 mm at the 2.9 Hz step, sways 30 mm at the stride, rolls ±6° and pitches
/// ±5°; at frame `k`.
fn sprint(k: u32, look: Look) -> Frame {
    let t = f64::from(k) * DT;
    let plan = DVec3::new(5.2 * t, 1.64, 0.0);
    let bob = 0.045 * det::sin(2.0 * PI * 2.9 * t);
    let sway = 0.030 * det::sin(2.0 * PI * 1.45 * t);
    Frame {
        plan_eye: plan,
        head_eye: plan + DVec3::new(0.0, bob, sway),
        head_tilt: Tilt {
            roll: 6.0 * DEG * det::sin(2.0 * PI * 1.45 * t),
            pitch: 5.0 * DEG * det::sin(2.0 * PI * 2.9 * t),
        },
        look,
        sprinting: true,
        ..Frame::default()
    }
}

/// PER-18 (a): through 10 s of sprinting, 10 s of a rough off-road cab (the head tossed ±10° in roll and ±8° in
/// pitch, 40 mm about) and a fall, the default camera's disturbance stays within 0.8° of roll and 1.0° of pitch and
/// the bob within 28 mm; with Horizon Lock both are exactly zero.
#[test]
fn per_18_comfort_clamps() {
    let look = Look { yaw: 0.3, pitch: -0.1 };
    for lock in [false, true] {
        let settings = Settings { horizon_lock: lock, ..Settings::default() };
        let mut cam = FirstPerson::new();
        let mut worst = [0.0_f64; 3];
        for k in 0..1_200 {
            let frame = if k < 600 {
                sprint(k, look)
            } else {
                let t = f64::from(k) * DT;
                let seat = DVec3::new(0.0, 1.2, 0.0);
                Frame {
                    plan_eye: seat,
                    head_eye: seat + DVec3::new(0.04 * rough(t, 1.0), 0.04 * rough(t, 2.0), 0.04 * rough(t, 3.0)),
                    head_tilt: Tilt { roll: 10.0 * DEG * rough(t, 4.0), pitch: 8.0 * DEG * rough(t, 5.0) },
                    look,
                    tremor: DVec3::new(0.0, 0.004 * rough(t, 6.0), 0.0),
                    ..Frame::default()
                }
            };
            let v = cam.update(&frame, &settings, DT);
            worst[0] = worst[0].max(v.roll.abs());
            worst[1] = worst[1].max((v.pitch - look.pitch).abs());
            worst[2] = worst[2].max((v.eye.y - frame.plan_eye.y).abs());
            assert_eq!(v.yaw, look.yaw);
        }
        eprintln!(
            "lock {lock}: roll {:.3}°, pitch {:.3}°, bob {:.1} mm",
            worst[0] / DEG,
            worst[1] / DEG,
            worst[2] * 1e3
        );
        if lock {
            assert!(worst[0] == 0.0 && worst[1] == 0.0);
        } else {
            assert!(worst[0] <= 0.8 * DEG && worst[1] <= 1.0 * DEG && worst[0] > 0.0);
        }
        assert!(worst[2] <= 0.028 + 0.0015);
    }
}

/// PER-18 (a)'s fall: the head tumbles a full turn in roll and in yaw over a second; the view's yaw stays the
/// look's (no spin), its roll within 8°, the eye following smoothly as the head drops and rises again; once up, the
/// view blends back to the eye within 0.35 s with no jump.
#[test]
fn per_18_fall_never_spins() {
    let look = Look { yaw: 1.0, pitch: 0.0 };
    let settings = Settings::default();
    let mut cam = FirstPerson::new();
    let standing = |_: u32| Frame {
        plan_eye: DVec3::new(0.0, 1.64, 0.0),
        head_eye: DVec3::new(0.0, 1.64, 0.0),
        look,
        ..Frame::default()
    };
    for k in 0..30 {
        cam.update(&standing(k), &settings, DT);
    }
    let mut last = cam.update(&standing(30), &settings, DT);
    let mut worst_roll: f64 = 0.0;
    let mut worst_jump: f64 = 0.0;
    for k in 0..120_u32 {
        let t = f64::from(k) * DT;
        let fall = if k < 60 { Fall::Falling } else { Fall::GettingUp };
        let low = (1.64 - 1.4 * t).max(0.2);
        let y = if k < 60 { low } else { 0.2 + 1.44 * (f64::from(k) - 60.0) / 60.0 };
        let head = DVec3::new(0.5 * t.min(1.0), y, 0.0);
        let frame = Frame {
            plan_eye: head,
            head_eye: head,
            head_tilt: Tilt { roll: 2.0 * PI * t, pitch: 0.7 * det::sin(5.0 * t) },
            look,
            fall,
            ..Frame::default()
        };
        let v = cam.update(&frame, &settings, DT);
        assert_eq!(v.yaw, look.yaw);
        worst_roll = worst_roll.max(v.roll.abs());
        worst_jump = worst_jump.max((v.eye - last.eye).length());
        last = v;
    }
    // Up again: the blend back.
    let up =
        Frame { plan_eye: DVec3::new(1.0, 1.64, 0.0), head_eye: DVec3::new(1.0, 1.64, 0.0), look, ..Frame::default() };
    let mut frames = 0;
    loop {
        let v = cam.update(&up, &settings, DT);
        worst_jump = worst_jump.max((v.eye - last.eye).length());
        last = v;
        frames += 1;
        if (v.eye - up.plan_eye).length() < 1e-12 || frames > 60 {
            break;
        }
    }
    eprintln!(
        "fall: roll at most {:.2}°, largest frame-to-frame move {:.3} m, back in {frames} frames",
        worst_roll / DEG,
        worst_jump
    );
    assert!(worst_roll <= 8.0 * DEG);
    assert!(f64::from(frames) * DT <= 0.35 + DT + 1e-9);
    assert!(worst_jump < 0.05, "{worst_jump}");
}

/// PER-19 (c)'s camera: walking at a 1.9 Hz cadence the head's 45 mm bob shows as about 8 mm (0.18 of it, under the
/// 18 mm clamp) and its 30 mm sway under 10 mm; a 0.38 m step-up in the plan moves the eye the same frame, no lag.
#[test]
fn per_19_bob_and_step_up() {
    let look = Look::default();
    let settings = Settings::default();
    let mut cam = FirstPerson::new();
    let mut bob: f64 = 0.0;
    let mut sway: f64 = 0.0;
    for k in 0..600_u32 {
        let t = f64::from(k) * DT;
        let plan = DVec3::new(1.4 * t, 1.64, 0.0);
        let head = plan + DVec3::new(0.0, 0.045 * det::sin(2.0 * PI * 1.9 * t), 0.030 * det::sin(2.0 * PI * 0.95 * t));
        let v = cam.update(&Frame { plan_eye: plan, head_eye: head, look, ..Frame::default() }, &settings, DT);
        bob = bob.max((v.eye.y - plan.y).abs());
        sway = sway.max((v.eye.z - plan.z).abs());
    }
    eprintln!("walking: bob {:.2} mm, sway {:.2} mm", bob * 1e3, sway * 1e3);
    assert!(bob <= 0.018 && (bob - crate::vor::soft_clamp(0.18 * 0.045, 0.018)).abs() < 1e-5);
    assert!(sway <= 0.010);
    let mut cam = FirstPerson::new();
    for k in 0..40_u32 {
        let rise = if k < 20 { 0.0 } else { 0.38 };
        let plan = DVec3::new(0.0, 1.64 + rise, 0.0);
        let v = cam.update(&Frame { plan_eye: plan, head_eye: plan, look, ..Frame::default() }, &settings, DT);
        assert!((v.eye - plan).length() < 1e-12, "frame {k}: lag {}", (v.eye - plan).length());
    }
}

/// The field of view is held to 65–105° and the inspect zoom narrows it 15° over 0.2 s; the eye is nudged off a
/// pillar 3 cm away to 6 cm, and no more than 3 cm.
#[test]
fn fov_zoom_and_clearance() {
    let mut cam = FirstPerson::new();
    let wide = Settings { fov: 130.0, ..Settings::default() };
    let f = Frame { plan_eye: DVec3::Y, head_eye: DVec3::Y, ..Frame::default() };
    assert_eq!(cam.update(&f, &wide, DT).fov, 105.0);
    let mut fov = Vec::new();
    for _ in 0..20 {
        fov.push(cam.update(&Frame { inspect: true, ..f }, &Settings::default(), DT).fov);
    }
    assert!(fov.windows(2).all(|w| w[1] <= w[0]));
    assert!((fov[11] - 65.0).abs() < 1e-9 && (fov[10] - 65.0).abs() > 1e-9, "{fov:?}");
    let pillar = Frame { nearest: Some(DVec3::new(0.03, 1.0, 0.0)), ..f };
    let v = cam.update(&pillar, &Settings::default(), DT);
    assert!((v.eye - DVec3::new(-0.03, 1.0, 0.0)).length() < 1e-12 && v.near == 0.03);
    let touching = Frame { nearest: Some(DVec3::new(0.001, 1.0, 0.0)), ..f };
    let v = cam.update(&touching, &Settings::default(), DT);
    assert!((v.eye.x + 0.03).abs() < 1e-12);
}

/// A long frame, as a heavy scene gives, never throws the eye about: at a quarter of a second it nears a still head each
/// frame and does not pass it, and where it is after half a second is the same in two frames as in thirty.
#[test]
fn a_long_frame_never_throws_the_falling_eye() {
    let standing = Frame { plan_eye: DVec3::Y * 1.64, head_eye: DVec3::Y * 1.64, ..Frame::default() };
    let lying = Frame { head_eye: DVec3::Y * 0.2, fall: Fall::Falling, ..Frame::default() };
    let settings = Settings::default();
    let half = |frames: u32| {
        let mut cam = FirstPerson::new();
        cam.update(&standing, &settings, DT);
        let mut high = 1.64;
        for _ in 0..frames {
            let y = cam.update(&lying, &settings, 0.5 / f64::from(frames)).eye.y;
            assert!(y > 0.2 && y < high, "{y} after {high}, {frames} frames");
            high = y;
        }
        high
    };
    assert!((half(2) - half(30)).abs() < 1e-12);
}

/// A camera whose first sight is of a fall, as in a world just loaded, starts at the head and not at the world's origin.
#[test]
fn a_camera_that_wakes_to_a_fall_starts_at_the_head() {
    let head = DVec3::new(4_000.0, 0.3, -900.0);
    let frame = Frame { plan_eye: head, head_eye: head, fall: Fall::Falling, ..Frame::default() };
    let v = FirstPerson::new().update(&frame, &Settings::default(), DT);
    assert!((v.eye - head).length() < 1e-9, "{v:?}");
}
