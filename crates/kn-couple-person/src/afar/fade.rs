//! The change from one body to a full one and back, as it is drawn: the figure goes from how it was seen to how it is within a step's time, and
//! nothing leaps (decisions §1622). It is drawing alone: no solver knows of it.

use kn_math::{DQuat, DVec3};
use kn_physics::Pose;

/// How long it takes, s: about half a step's time (estimate).
const TAKES: f64 = 0.35;
/// The farthest a segment is drawn from where it is, m: whoever was put elsewhere is seen there at once.
const FAR: f64 = 1.0;

/// How far each segment was seen from where it is, as someone changed, and how long ago that was.
#[derive(Clone, Copy, Debug)]
pub struct Fade {
    off: [(DVec3, DQuat); 15],
    since: f64,
}

impl Fade {
    /// Someone last seen as `was` who stands as `now`, just changed; none if they were put elsewhere.
    #[must_use]
    pub fn between(was: &[Pose; 15], now: &[Pose; 15]) -> Option<Self> {
        let mut off = [(DVec3::ZERO, DQuat::IDENTITY); 15];
        for (slot, (was, now)) in off.iter_mut().zip(was.iter().zip(now)) {
            *slot = (was.position - now.position, was.rotation * now.rotation.conjugate());
        }
        off.iter().all(|(p, _)| p.length() < FAR).then_some(Self { off, since: 0.0 })
    }

    /// How they are seen `dt` seconds on, standing as `now`; none once they are seen as they are.
    #[must_use]
    pub fn on(&mut self, dt: f64, now: &[Pose; 15]) -> Option<[Pose; 15]> {
        self.since += dt;
        let t = self.since / TAKES;
        if t >= 1.0 {
            return None;
        }
        // From all of it to none, beginning and ending without a jerk.
        let left = 1.0 - t * t * (3.0 - 2.0 * t);
        let mut seen = *now;
        for (pose, (p, q)) in seen.iter_mut().zip(self.off) {
            pose.position += p * left;
            pose.rotation = DQuat::IDENTITY.slerp(q, left) * pose.rotation;
        }
        Some(seen)
    }
}
