//! A tree at rest: whether it still moves, and putting it to sleep.

use kn_body::Sv;

use crate::Tree;

/// A tree whose every point moves slower than this (m/s) for the world's sleep time falls asleep.
pub const SLEEP_SPEED: f64 = 0.05;

/// Whether a tree is awake and its fastest point moves at [`SLEEP_SPEED`] or more (`None` if it is asleep or has no
/// links), and whether the sleep update's island-less pass would change it (a still time to reset, or no links and
/// awake).
pub fn speed(t: &Tree) -> (Option<bool>, bool) {
    let fast = (!t.asleep && !t.links.is_empty()).then(|| {
        t.links
            .iter()
            .enumerate()
            .map(|(i, l)| t.point_velocity(i, l.pose.position).length() + l.v.ang.length())
            .fold(0.0, kn_math::det::max)
            >= SLEEP_SPEED
    });
    (fast, !t.asleep && (t.links.is_empty() || t.still_time != 0.0))
}

/// Puts a tree to sleep: still, and skipped by the solver until something wakes it.
pub fn sleep(t: &mut Tree) {
    t.asleep = true;
    t.root_w = kn_math::DVec3::ZERO;
    t.root_v = kn_math::DVec3::ZERO;
    t.root_sv = Sv::ZERO;
    for l in &mut t.links {
        l.qd = kn_math::DVec3::ZERO;
        l.v = Sv::ZERO;
        // A tree stopped after a failed step kept that step's reference points, not finite, and a point's velocity
        // read `0 × NaN` (the fuzzer).
        l.dyn_.at = l.pose.position;
    }
}
