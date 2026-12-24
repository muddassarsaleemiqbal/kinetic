//! A tree at rest: whether it still moves, and putting it to sleep.

use kn_body::Sv;
use kn_units::{Meters, MetersPerSecond, Seconds};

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
    l.riders
        .iter()
        .map(|r| {
            let own = r.offset.position.length() + reach(r.mass, r.inertia);
            // A load's own reach out from its centre, read from its inertia's trace as a body's is.
            let load = r.load.map_or(0.0, |load| {
                let trace = load.inertia.x_axis.x + load.inertia.y_axis.y + load.inertia.z_axis.z;
                let centre = r.offset.transform_point(load.centre).length();
                centre + if load.mass > 0.0 { kn_math::det::sqrt(1.5 * trace / load.mass) } else { 0.0 }
            });
            kn_math::det::max(own, load)
        })
        .fold(0.0, kn_math::det::max)
}

/// Whether a tree is awake and its fastest point moves at [`SLEEP_SPEED`] or more (`None` if it is asleep or has no
/// links) and its sleep window ([`renew`]) has not held it within [`SLEEP_RANGE`], and whether the sleep update's
/// island-less pass would change it (a still time to reset, or no links and
/// awake). A link's fastest point moves at most its centre's speed and its turn rate times its reach ([`reach`]): the
/// turn rate alone, read as a speed, held two 80 mm members lying crossed on the ground awake for good at 0.05 rad/s,
/// their corners moving 6 mm/s.
///
/// A tree whose fastest point moves at [`WINDOW_SPEED`] or more is moving whatever its window says (round 21 review,
/// finding 4).
pub fn speed(t: &Tree) -> (Option<bool>, bool) {
    let fast = (!t.asleep && !t.links.is_empty()).then(|| {
        let fastest = fastest_point_m(t);
        if fastest >= WINDOW_SPEED.value() {
            true
        } else if has_window(t) {
            !in_range(t)
        } else {
            fastest >= SLEEP_SPEED
        }
    });
    (fast, !t.asleep && (t.links.is_empty() || t.still_time != 0.0))
}

/// The fastest point's speed (m/s) above which the sleep window cannot overrule a tree's velocity: ten times
/// [`SLEEP_SPEED`], well above the phantom velocities the window is there for (a deep pile's 41 mm/s, [`SLEEP_RANGE`]).
/// It also keeps a spinning link from aliasing in the window: a link that turns about a whole turn between two sleep
/// updates comes back to its window's orientation and reads still, which takes `ω ≥ π / Δt` (188 rad/s at a 60 Hz
/// update); with the smallest link the builder allows (5 mm, its half-diagonal 4.3 mm) its point then moves at
/// 0.81 m/s or more, past this. A coasting 3,600 rpm rotor, one turn an update, slept and stopped dead (round 21
/// review, finding 4). [`renew`] also starts the window again whenever a link turns a quarter turn or more between
/// updates, for slower updates.
pub const WINDOW_SPEED: MetersPerSecond = MetersPerSecond::new(0.5);

/// How far any point of a still tree may go over its sleep window, m. Over the world's sleep time of 0.5 s it allows an
/// average of 4 mm/s, a twelfth of [`SLEEP_SPEED`]: a tree whose points stay within this of where they were for that
/// long is still, whatever its velocity reads at a step's end. A deep pile's velocities there are the relaxing pass's
/// unconverged part of each step's `g h` (41 mm/s at 240 Hz), which the next biased pass takes back as position
/// (`docs/decisions.md` §31, "phantom velocities", and §37); its points' places do not move. Box2D and Bullet sleep on
/// velocity alone, over a time (Catto, Box2D `b2_timeToSleep`; Coumans, Bullet `btRigidBody::updateDeactivation`);
/// this tests the motion that velocity stands for, over the same time.
pub const SLEEP_RANGE: Meters = Meters::new(2e-3);

/// Whether a tree's window has anything to say: it has been started and the tree's links have not changed since. A
/// tree without one is judged by its speed alone, because an absent window is not evidence of motion.
fn has_window(t: &Tree) -> bool {
    t.rest.len() == t.links.len() && !t.links.is_empty()
}

/// How far any point of a tree has gone since its sleep window started: for each link, its centre's displacement plus
/// its turn times its reach (the turn bounded by `π sin(θ/2)`, the quaternion's vector part); infinite when the
/// window must start again (no window, or the tree's links changed).
#[must_use]
pub fn excursion(t: &Tree) -> Meters {
    Meters::new(excursion_m(t))
}

/// [`excursion`], m.
fn excursion_m(t: &Tree) -> f64 {
    if t.rest.len() != t.links.len() || t.links.is_empty() {
        return f64::INFINITY;
    }
    t.links
        .iter()
        .zip(&t.rest)
        .map(|(l, r)| {
            let turn = (r.rotation.conjugate() * l.pose.rotation).xyz().length();
            (l.pose.position - r.position).length() + core::f64::consts::PI * turn * link_reach(l)
        })
        .fold(0.0, kn_math::det::max)
}

/// How long a window must run before a tree that has stayed within [`SLEEP_RANGE`] in it counts as still, s: the
/// world's sleep time (`kn-physics`, `SLEEP_TIME`).
pub const WINDOW: Seconds = Seconds::new(0.5);

/// Whether a tree's window says it is still: its points have gone no farther since the window started than
/// [`SLEEP_RANGE`], or, once the window has run longer than [`WINDOW`], than an average of `SLEEP_RANGE / WINDOW`
/// (4 mm/s) over its age: a settling creep, not motion (the window then starts again). The second clause once read
/// any tree whose window had run [`WINDOW`] as still at the update it left its range, however far it had gone: a box
/// still for 0.6 s and knocked 50 mm away at 3 m/s read still, and could fall asleep in the air (round 21 review,
/// finding 4).
fn in_range(t: &Tree) -> bool {
    excursion_m(t) <= SLEEP_RANGE.value() * kn_math::det::max(1.0, t.rest_age / WINDOW.value())
}

/// Whether a tree's points have gone no farther than [`SLEEP_RANGE`] since its window started, whatever the window's
/// age: how a driven tree is judged still (`kn-physics`, `sleep.rs`). A drive can turn a tree slower than
/// [`SLEEP_SPEED`] for longer than the sleep time (a 2 N·m surplus on a 26 kg·m² arm reaches 0.038 m/s at its tip
/// in 0.5 s), so its speed alone does not show that it is at rest; where its points went does. Without
/// [`in_range`]'s allowance for a settling creep, a drive that creeps restarts the window and keeps the tree awake.
#[must_use]
pub fn in_strict_range(t: &Tree) -> bool {
    excursion_m(t) <= SLEEP_RANGE.value()
}

/// Starts a tree's sleep window again where it now stands, if it has gone past [`SLEEP_RANGE`] since the last start,
/// else counts `dt` on it. Returns whether it started again.
///
/// A tree with a link that turned a quarter turn or more since the last update (`|ω| dt ≥ π/2`) has its window
/// emptied instead, so it does not count as still by it at the next update: a link turning about a whole turn between
/// updates would come back to the window's orientation ([`WINDOW_SPEED`]).
pub fn renew(t: &mut Tree, dt: Seconds) -> bool {
    let dt = dt.value();
    if t.asleep {
        return false;
    }
    if t.links.iter().any(|l| l.v.ang.length() * dt >= core::f64::consts::FRAC_PI_2) {
        t.rest.clear();
        t.rest_age = 0.0;
        return true;
    }
    if excursion_m(t) <= SLEEP_RANGE.value() {
        t.rest_age += dt;
        return false;
    }
    t.rest.clear();
    t.rest.extend(t.links.iter().map(|l| l.pose));
    t.rest_age = 0.0;
    true
}

/// A bound on the speed of a tree's fastest point: each link's centre speed plus its turn rate times its reach.
#[must_use]
pub fn fastest_point(t: &Tree) -> MetersPerSecond {
    MetersPerSecond::new(fastest_point_m(t))
}

/// [`fastest_point`], m/s.
fn fastest_point_m(t: &Tree) -> f64 {
    t.links
        .iter()
        .enumerate()
        .map(|(i, l)| t.point_velocity(i, l.pose.position).length() + l.v.ang.length() * link_reach(l))
        .fold(0.0, kn_math::det::max)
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
        if let Some(s) = l.slide.as_deref_mut() {
            s.rate = kn_math::DVec3::ZERO;
        }
        // A tree stopped after a failed step kept that step's reference points, not finite, and a point's velocity
        // read `0 × NaN` (the fuzzer).
        l.dyn_.at = l.pose.position;
    }
}

#[cfg(test)]
mod tests;
