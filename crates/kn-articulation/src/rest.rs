//! A tree at rest: whether it still moves, and putting it to sleep.

use kn_body::Sv;

use crate::Tree;

/// A tree whose every point moves slower than this (m/s) for the world's sleep time falls asleep.
pub const SLEEP_SPEED: f64 = 0.05;

/// How far a link's farthest point may lie from its centre of mass: the half-diagonal of the solid cuboid with its
/// principal moments. A cuboid of sides `a`, `b`, `c` has `I₁ = m (b² + c²)/12` and its turns (Meriam & Kraige,
/// *Dynamics*, table D/4), so `a² + b² + c² = 6 (I₁ + I₂ + I₃)/m` and its half-diagonal is `√(1.5 (I₁ + I₂ + I₃)/m)`:
/// exact for a cuboid and a thin rod, 1.34 times a solid sphere's radius.
fn reach(mass: f64, inertia: kn_math::DVec3) -> f64 {
    if mass > 0.0 { kn_math::det::sqrt(1.5 * (inertia.x + inertia.y + inertia.z) / mass) } else { 0.0 }
}

/// How far a link's farthest point may lie from its centre of mass: [`reach`] for a link that is one body; for a
/// composite, each rider's own reach out from where it rides, the farthest. Read from the composite's combined
/// inertia, a light rider far out was not bounded: a 1 m rod welded to a 40 times heavier cube read 0.187 m, its
/// own centre 0.537 m out, and the pair fell asleep turning at 0.2 rad/s (round 13 review, finding 9).
fn link_reach(l: &crate::Link) -> f64 {
    if l.riders.is_empty() {
        return reach(l.mass, l.inertia);
    }
    l.riders.iter().map(|r| r.offset.position.length() + reach(r.mass, r.inertia)).fold(0.0, kn_math::det::max)
}

/// Whether a tree is awake and its fastest point moves at [`SLEEP_SPEED`] or more (`None` if it is asleep or has no
/// links), and whether the sleep update's island-less pass would change it (a still time to reset, or no links and
/// awake). A link's fastest point moves at most its centre's speed and its turn rate times its reach ([`reach`]): the
/// turn rate alone, read as a speed, held two 80 mm members lying crossed on the ground awake for good at 0.05 rad/s,
/// their corners moving 6 mm/s.
pub fn speed(t: &Tree) -> (Option<bool>, bool) {
    let fast = (!t.asleep && !t.links.is_empty()).then(|| {
        t.links
            .iter()
            .enumerate()
            .map(|(i, l)| t.point_velocity(i, l.pose.position).length() + l.v.ang.length() * link_reach(l))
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
