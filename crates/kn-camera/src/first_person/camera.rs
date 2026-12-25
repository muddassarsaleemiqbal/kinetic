//! The first-person filter.

use kn_math::{DVec3, det};

use super::parts::{Fall, Frame, Settings, View};
use crate::vor::{HighPass, soft_clamp};

/// The vertical bob's clamp walking, m (§2.1).
const BOB_WALK: f64 = 0.018;
/// Sprinting, m.
const BOB_SPRINT: f64 = 0.028;
/// The sideways sway's clamp, m; fore and aft is held to the same (estimate, `docs/decisions.md` §466).
const SWAY: f64 = 0.010;
/// The cab's micro-tremor's clamp, m.
const TREMOR: f64 = 0.0015;
/// The disturbance roll's clamp, radians: 0.8°.
const ROLL: f64 = 0.8 * core::f64::consts::PI / 180.0;
/// The disturbance pitch's clamp: 1.0°.
const PITCH: f64 = core::f64::consts::PI / 180.0;
/// The high pass's corner on the head's tilt, Hz: slower tilt (a lean, a held head) is the gaze's to cancel
/// (estimate, §466).
const TILT_CORNER: f64 = 0.3;
/// The soft tilt allowed in a fall: 8°.
const FALL_TILT: f64 = 8.0 * core::f64::consts::PI / 180.0;
/// The fall's follow: a critically damped spring of this natural frequency, rad/s (estimate, §466).
const FALL_FOLLOW: f64 = 10.0;
/// The blend back to the eye after getting up, s.
const BLEND_BACK: f64 = 0.35;
/// The inspect zoom's narrowing, degrees, and its time, s.
const ZOOM: f64 = 15.0;
/// The zoom's time.
const ZOOM_TIME: f64 = 0.2;
/// The narrowest and widest field of view, degrees.
const FOV_RANGE: (f64, f64) = (65.0, 105.0);
/// The near plane, m.
const NEAR: f64 = 0.03;
/// The eye keeps this far from the cab's interior, m, moving at most [`NUDGE`] to do so.
const CLEARANCE: f64 = 0.06;
/// The most the eye is nudged off the interior, m.
const NUDGE: f64 = 0.03;

/// The first-person camera's state.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FirstPerson {
    tilt: HighPass,
    zoom: f64,
    follow: DVec3,
    follow_v: DVec3,
    fallen: Option<View>,
    down: bool,
    blend: f64,
    /// Where the eye was last; none before the first frame.
    last: Option<DVec3>,
}

/// `3x² − 2x³` on [0, 1].
fn smooth(x: f64) -> f64 {
    let x = det::clamp(x, 0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

impl FirstPerson {
    /// A camera that has seen nothing yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The view for `frame` after `dt` (the design updates at 60 Hz).
    pub fn update(&mut self, frame: &Frame, settings: &Settings, dt: f64) -> View {
        let target = if frame.inspect { 1.0 } else { 0.0 };
        let rate = dt.max(0.0) / ZOOM_TIME;
        self.zoom = if self.zoom < target { (self.zoom + rate).min(target) } else { (self.zoom - rate).max(target) };
        let fov = det::clamp(settings.fov, FOV_RANGE.0, FOV_RANGE.1) - ZOOM * smooth(self.zoom);
        let mut view = match frame.fall {
            Fall::Upright => {
                if self.down {
                    self.down = false;
                    self.blend = 1.0;
                }
                let upright = self.upright(frame, settings, dt);
                match self.fallen {
                    Some(from) if self.blend > 0.0 => {
                        self.blend = (self.blend - dt.max(0.0) / BLEND_BACK).max(0.0);
                        if self.blend == 0.0 {
                            self.fallen = None;
                        }
                        lerp(&upright, &from, smooth(self.blend))
                    }
                    _ => upright,
                }
            }
            Fall::Falling | Fall::GettingUp => self.falling(frame, settings, dt),
        };
        view.fov = fov;
        view.near = NEAR;
        self.last = Some(view.eye);
        view
    }

    /// The eye on the plan with the head's own motion as clamped feel, the horizon held.
    fn upright(&mut self, frame: &Frame, settings: &Settings, dt: f64) -> View {
        let s = det::clamp(settings.bob_scale, 0.0, 1.0);
        let (forward, right) = (frame.look.forward(), frame.look.right());
        let d = (frame.head_eye - frame.plan_eye) * s;
        let bob = if frame.sprinting { BOB_SPRINT } else { BOB_WALK };
        let feel = DVec3::Y * soft_clamp(d.y, bob)
            + right * soft_clamp(d.dot(right), SWAY)
            + forward * soft_clamp(d.dot(forward), SWAY);
        let tremor = DVec3::new(
            soft_clamp(frame.tremor.x, TREMOR),
            soft_clamp(frame.tremor.y, TREMOR),
            soft_clamp(frame.tremor.z, TREMOR),
        );
        let eye = clear(frame.plan_eye + feel + tremor, frame.nearest);
        let quick = self.tilt.run(frame.head_tilt.minus(frame.reference), TILT_CORNER, dt);
        let (roll, pitch) = if settings.horizon_lock {
            (0.0, frame.look.pitch)
        } else {
            (
                frame.reference.roll + soft_clamp(s * quick.roll, ROLL),
                frame.look.pitch + frame.reference.pitch + soft_clamp(s * quick.pitch, PITCH),
            )
        };
        View { eye, yaw: frame.look.yaw, pitch, roll, fov: 0.0, near: NEAR }
    }

    /// Decoupled from the skull: the eye follows the head on a damped spring, the tilt soft and at most 8°, the
    /// yaw the look's alone, so the view never spins with a tumbling head.
    fn falling(&mut self, frame: &Frame, settings: &Settings, dt: f64) -> View {
        if !self.down {
            self.down = true;
            self.follow = self.last.unwrap_or(frame.head_eye);
            self.follow_v = DVec3::ZERO;
            self.blend = 0.0;
        }
        // Critically damped, exactly over the frame: summed by Euler's rule it swung out further each frame past 83 ms.
        let (w, h) = (FALL_FOLLOW, dt.max(0.0));
        let (from, fades) = (self.follow - frame.head_eye, det::exp(-w * h));
        let quick = self.follow_v + from * w;
        self.follow = frame.head_eye + (from + quick * h) * fades;
        self.follow_v = (self.follow_v - quick * (w * h)) * fades;
        let tilt = frame.head_tilt.minus(frame.reference);
        let (roll, pitch) = if settings.horizon_lock {
            (0.0, frame.look.pitch)
        } else {
            (soft_clamp(tilt.roll, FALL_TILT), frame.look.pitch + soft_clamp(tilt.pitch, FALL_TILT))
        };
        let view = View { eye: self.follow, yaw: frame.look.yaw, pitch, roll, fov: 0.0, near: NEAR };
        self.fallen = Some(view);
        self.tilt.reset();
        view
    }
}

/// The eye nudged off the interior point `nearest` to keep 6 cm from it, by at most 3 cm.
fn clear(eye: DVec3, nearest: Option<DVec3>) -> DVec3 {
    match nearest {
        Some(p) => {
            let away = eye - p;
            let d = away.length();
            if d < CLEARANCE && d > 1e-9 { eye + away / d * (CLEARANCE - d).min(NUDGE) } else { eye }
        }
        None => eye,
    }
}

/// `a` towards `b` by `t`.
fn lerp(a: &View, b: &View, t: f64) -> View {
    let mix = |x: f64, y: f64| x + (y - x) * t;
    let dyaw = det::atan2(det::sin(b.yaw - a.yaw), det::cos(b.yaw - a.yaw));
    View {
        eye: a.eye + (b.eye - a.eye) * t,
        yaw: a.yaw + dyaw * t,
        pitch: mix(a.pitch, b.pitch),
        roll: mix(a.roll, b.roll),
        fov: mix(a.fov, b.fov),
        near: a.near,
    }
}
