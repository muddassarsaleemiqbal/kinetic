//! The input's intent and look.

use core::f64::consts::FRAC_PI_2;

use kn_units::MetersPerSecond;

use super::{Buttons, Intent, Look, Pace, PersonInput};

const FRESH: MetersPerSecond = MetersPerSecond::new(5.2);

/// `W` walks forward at 1.4 m/s along the look; `W` and `D` together are held to the pace's speed; `Shift` sprints
/// at 5.2 m/s unless tired; crouching is slow and lowers the eye to 1.02 m; letting go stops on the next step.
#[test]
fn keys_to_intent() {
    let look = Look { yaw: FRAC_PI_2, pitch: 0.0 };
    let w = PersonInput { move_axes: [0.0, 1.0], ..PersonInput::default() };
    let i = Intent::of(&w, look, Pace::Walk, FRESH);
    assert!((i.velocity - look.forward() * 1.4).length() < 1e-12 && (i.velocity.z - 1.4).abs() < 1e-12);
    let wd = PersonInput { move_axes: [1.0, 1.0], ..w };
    assert!((Intent::of(&wd, look, Pace::Walk, FRESH).velocity.length() - 1.4).abs() < 1e-12);
    let sprint = PersonInput { buttons: Buttons::SPRINT, ..w };
    assert!((Intent::of(&sprint, look, Pace::Walk, FRESH).velocity.length() - 5.2).abs() < 1e-12);
    let tired = Intent::of(&sprint, look, Pace::Walk, MetersPerSecond::new(1.6));
    assert!((tired.velocity.length() - 1.6).abs() < 1e-12);
    let crouch = PersonInput { buttons: Buttons::SPRINT.with(Buttons::CROUCH), ..w };
    let c = Intent::of(&crouch, look, Pace::Jog, FRESH);
    assert!((c.velocity.length() - 0.7).abs() < 1e-12 && (c.eye_height.value() - 1.02).abs() < 1e-12 && c.crouch);
    let none = Intent::of(&PersonInput::default(), look, Pace::Jog, FRESH);
    assert_eq!(none.velocity.length(), 0.0);
}

/// The mouse turns the look 1:1: right turns towards +z, down looks down, the pitch stops at 89°, the yaw wraps;
/// the wheel steps the pace and holds at its ends.
#[test]
fn mouse_and_wheel() {
    let l = Look::default().turned(&PersonInput { look_delta: [0.25, 0.1], ..PersonInput::default() });
    assert!((l.yaw - 0.25).abs() < 1e-15 && (l.pitch + 0.1).abs() < 1e-15);
    assert!(l.right().z > 0.0 && l.gaze().y < 0.0);
    let up = Look::default().turned(&PersonInput { look_delta: [0.0, -10.0], ..PersonInput::default() });
    assert!((up.pitch - (FRAC_PI_2 - core::f64::consts::PI / 180.0)).abs() < 1e-15);
    let round = Look { yaw: 3.0, pitch: 0.0 }.turned(&PersonInput { look_delta: [0.5, 0.0], ..PersonInput::default() });
    assert!((round.yaw - (3.5 - 2.0 * core::f64::consts::PI)).abs() < 1e-12);
    assert_eq!(Pace::Walk.stepped(1), Pace::Jog);
    assert_eq!(Pace::Walk.stepped(5), Pace::Jog);
    assert_eq!(Pace::Walk.stepped(-3), Pace::Slow);
}
