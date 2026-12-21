//! A vehicle's shown pose between its simulation's steps (`lod-systems.md` §4.1). Its last two steps' states are
//! kept: at a time between them the position is the cubic Hermite through their positions and velocities, the
//! orientation the first's turned by the Hermite of the rotation vector between them (with the two spins as its
//! slopes), and each wheel's angle the Hermite of its angle and rate; past the last step, the position runs on with
//! its velocity and the acceleration the two steps imply, the orientation with its spin, each wheel with its rate.

use kn_math::{DQuat, DVec3};
use kn_units::Seconds;

/// One step's state, as the simulation left it.
#[derive(Clone, Debug, PartialEq)]
pub struct Keyframe {
    /// When.
    pub at: Seconds,
    /// Where (world).
    pub position: DVec3,
    /// How fast it moves (world).
    pub velocity: DVec3,
    /// How it is turned.
    pub rotation: DQuat,
    /// How fast it turns (world).
    pub spin: DVec3,
    /// Each wheel's angle and rate, rad and rad/s.
    pub wheels: Vec<(f64, f64)>,
}

/// What is shown at one time.
#[derive(Clone, Debug, PartialEq)]
pub struct Pose {
    /// Where.
    pub position: DVec3,
    /// How it is turned.
    pub rotation: DQuat,
    /// Each wheel's angle, rad (not wrapped).
    pub wheels: Vec<f64>,
}

/// A vehicle's last two steps.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Track {
    last: Option<Keyframe>,
    before: Option<Keyframe>,
}

impl Track {
    /// Takes the simulation's newest step.
    pub fn push(&mut self, key: Keyframe) {
        self.before = self.last.replace(key);
    }

    /// What is shown at time `t`; `None` before the first step.
    #[must_use]
    pub fn at(&self, t: Seconds) -> Option<Pose> {
        let last = self.last.as_ref()?;
        match &self.before {
            Some(a) if t.value() < last.at.value() => Some(between(a, last, t.value())),
            before => Some(beyond(before.as_ref(), last, t.value())),
        }
    }
}

/// The cubic Hermite basis at a share `s` across: the weights of the start, its slope, the end and its slope.
fn basis(s: f64) -> [f64; 4] {
    let (s2, s3) = (s * s, s * s * s);
    [2.0 * s3 - 3.0 * s2 + 1.0, s3 - 2.0 * s2 + s, -2.0 * s3 + 3.0 * s2, s3 - s2]
}

/// Between two steps.
fn between(a: &Keyframe, b: &Keyframe, t: f64) -> Pose {
    let h = (b.at.value() - a.at.value()).max(1e-12);
    let s = kn_math::det::clamp((t - a.at.value()) / h, 0.0, 1.0);
    let [h0, h1, h2, h3] = basis(s);
    let position = a.position * h0 + a.velocity * (h * h1) + b.position * h2 + b.velocity * (h * h3);
    // In the first step's own axes: the rotation vector to the second, and the two spins.
    let back = a.rotation.inverse();
    let total = kn_math::rotation_vector(back * b.rotation);
    let turn = total * h2 + back * a.spin * (h * h1) + back * b.spin * (h * h3);
    let rotation = a.rotation * DQuat::from_scaled_axis(turn);
    let wheels = a
        .wheels
        .iter()
        .zip(&b.wheels)
        .map(|(&(x0, w0), &(x1, w1))| {
            // The second angle unwrapped to the turn the two rates imply.
            let ahead = x0 + 0.5 * (w0 + w1) * h;
            let x1 = x1 + core::f64::consts::TAU * libm::round((ahead - x1) / core::f64::consts::TAU);
            x0 * h0 + w0 * h * h1 + x1 * h2 + w1 * h * h3
        })
        .collect();
    Pose { position, rotation, wheels }
}

/// Past the last step.
fn beyond(before: Option<&Keyframe>, last: &Keyframe, t: f64) -> Pose {
    let dt = t - last.at.value();
    let accel = before.map_or(DVec3::ZERO, |a| {
        let h = last.at.value() - a.at.value();
        if h > 0.0 { (last.velocity - a.velocity) / h } else { DVec3::ZERO }
    });
    Pose {
        position: last.position + last.velocity * dt + accel * (0.5 * dt * dt),
        rotation: DQuat::from_scaled_axis(last.spin * dt) * last.rotation,
        wheels: last.wheels.iter().map(|&(x, w)| x + w * dt).collect(),
    }
}
