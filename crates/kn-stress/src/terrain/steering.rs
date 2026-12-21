//! A wheeled rig steered to its path: its front axle turned by the Stanley rule, each front wheel about the one centre.
//!
//! A rig of rigid wheels does not turn by being twisted. Held to its heading by a row through its middle, it is turned
//! against the sideways grip of four wheels fixed along it, each grip capped by the wheel's load of the step before,
//! and the load and the grip drive each other step by step until a wheel leaves the ground (`docs/decisions.md` §152,
//! T4's tractors; §265, T2's vehicles). So it steers, and its wheels hold it across.

use kn_math::DVec3;
use kn_physics::Pose;

/// The Stanley rule's gain on the front axle's miss across the path, 1/s, and its softening speed, m/s (Hoffmann et
/// al. 2007); the steering lock, degrees.
const GAIN: f64 = 2.0;
const SOFT: f64 = 1.0;
const LOCK: f64 = 50.0;

/// Where the path wants a rig's front axle: the point on it (x, z), the path's heading there (forward is
/// `(cos θ, 0, -sin θ)`) and its turn, the heading's rate per metre.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Aim {
    pub x: f64,
    pub z: f64,
    pub heading: f64,
    pub turn: f64,
}

/// The Stanley rule (Hoffmann, Tomlin, Montemerlo and Thrun, "Autonomous automobile trajectory tracking for off-road
/// driving", American Control Conference, 2007) for a rig at `pose` whose rear and front axles stand at `axles` along
/// its `x`, the path's point for its front axle `aim`, at `speed`: the front axle's angle, its heading's miss from the
/// path's plus `atan(k e / (v + v_s))` for the front axle's miss `e` across the path, plus the path's own turn
/// `atan(L κ)` for wheelbase `L`, within the steering lock; and the drive's rate along its heading, the speed plus the
/// gain times the front axle's miss along the path.
pub(crate) fn stanley(pose: Pose, [rear, front]: [f64; 2], aim: Aim, speed: f64) -> (f64, f64) {
    let base = front - rear;
    let (sin, cos) = (libm::sin(aim.heading), libm::cos(aim.heading));
    let axle = pose.transform_point(DVec3::X * front);
    let miss = DVec3::new(aim.x - axle.x, 0.0, aim.z - axle.z);
    let (along, across) = (miss.dot(DVec3::new(cos, 0.0, -sin)), miss.dot(DVec3::new(-sin, 0.0, -cos)));
    let f = pose.transform_point(DVec3::X) - pose.position;
    let facing = libm::atan2(-f.z, f.x);
    let angle = wrap(aim.heading - facing) + libm::atan(GAIN * across / (speed + SOFT)) + libm::atan(base * aim.turn);
    (angle.clamp(-LOCK.to_radians(), LOCK.to_radians()), speed + GAIN * along)
}

/// A front wheel `across` the body from its middle line, turned about the one centre the front axle's `angle` names
/// (Ackermann's geometry, `tan δ_w = L tan δ / (L + z_w tan δ)` for wheelbase `L`).
pub(crate) fn ackermann(base: f64, angle: f64, across: f64) -> f64 {
    let tan = libm::tan(angle);
    libm::atan(base * tan / (base + across * tan))
}

/// A direction along the ground, level and of unit length.
pub(super) fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z).normalize_or_zero()
}

/// `a` brought into (-π, π].
pub(super) fn wrap(a: f64) -> f64 {
    let tau = core::f64::consts::TAU;
    let r = libm::remainder(a, tau);
    if r <= -core::f64::consts::PI { r + tau } else { r }
}
