//! The straight path the narrow phase took each body to follow over a detection span (round 13 review, finding 1).
//!
//! The narrow phase finds a pair's points out to its relative speed at the search times the span
//! (`narrow.rs`, `collide`): it assumes each body goes on at the velocity it had then. Two bodies moving together at
//! 12 m/s find nothing across a 30 mm gap; brake one, and the other passes through it without either leaving the
//! bounds its own speed gave it. So each body also keeps to its path: its origin within [`DEVIATION`] of where its
//! velocity at the search would have taken it, its turn within that at its reach of what its rate then allowed,
//! both counted to the end of the coming step at its velocity now. Two bodies each within it close at most
//! `2 DEVIATION` beyond what the search reached for, inside the speculative margin, so no pair that had no points
//! can meet before the next search.

use kn_body::Pose;
use kn_math::DVec3;

use crate::Now;
use crate::narrow::MARGIN;

/// How far a body may stray from its path, in metres: a quarter of the speculative margin, so two bodies together
/// leave half of it. A body falling freely strays `½ g t²` in a 60 Hz span, 1.4 mm, plus 0.7 mm for the next step.
pub(crate) const DEVIATION: f64 = 0.25 * MARGIN;

/// A body's pose and motion when contacts were last found.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Path {
    pose: Pose,
    v: DVec3,
    w: DVec3,
    /// How long after the last search of every body it was read, s: one that strayed was searched for alone since (`broad/strayed.rs`).
    #[serde(default)]
    after: f64,
}

impl Path {
    /// The path from a body as it was read for the search.
    pub(crate) fn of(now: &Now) -> Option<Self> {
        Self::after(now, 0.0)
    }

    /// The path from a body as it was read `after` seconds past the last search of every body.
    pub(crate) fn after(now: &Now, after: f64) -> Option<Self> {
        Some(Self { pose: now.pose?, v: now.v, w: now.w, after })
    }

    /// Whether a body now at `pose`, moving at `v` and turning at `w` (its points' speed changed by at most `push` over
    /// the coming step by a force applied for it), of reach `reach`, `elapsed` seconds after the search, will have strayed more than [`DEVIATION`] from this path by the end of a step of `step` seconds: its
    /// origin from `x₀ + v₀ t`, or its farthest point by the turn beyond `|ω₀| t` (a turn of `θ` moves a point at
    /// `r` at most `θ r`; `θ ≤ π sin(θ/2)`, the vector part of the turn's quaternion).
    pub(crate) fn strays(
        &self,
        pose: Pose,
        (v, w, push): (DVec3, DVec3, f64),
        reach: f64,
        elapsed: f64,
        step: f64,
    ) -> bool {
        let t = elapsed + step - self.after;
        // A force applied for the coming step changes a point's speed by at most `push` over it: by at most
        // `push · step` where it ends.
        let off = (pose.position + v * step - self.pose.position - self.v * t).length() + push * step;
        let turned = core::f64::consts::PI * (pose.rotation * self.pose.rotation.conjugate()).xyz().length();
        let beyond = turned + w.length() * step - self.w.length() * t;
        let off = off + reach * kn_math::det::max(beyond, 0.0);
        // A non-finite pose has strayed.
        off.is_nan() || off > DEVIATION
    }
}
