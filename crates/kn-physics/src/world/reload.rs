//! A sleeping tree's mass changed slowly: checked statically instead of woken (`docs/decisions.md` §37).
//!
//! A mass set on a sleeping body (a bucket being filled) changes its equilibrium, and a change could reach a weld near
//! its strength. Waking for every change kept scene G's poured buckets, and every tree touching them, awake for the
//! whole pour. A change slower than [`QUIET_RATE`] of the body's mass a second, and no larger than that share in one go,
//! leaves the tree asleep; at each sleep cadence its group's welds, members and contacts are checked statically with
//! the new load, and it wakes if a weld or member nears its strength, a contact nears its friction cone, or the load's
//! path cannot be followed. A faster or larger change wakes it at once, as before.
//!
//! **The static check.** The extra weight `E = Δm g`, since the tree fell asleep, is passed down through the contacts
//! the tree rests on, each taking its share of the vertical load its normal impulses carried when it slept, to the
//! sleeping trees below, by descending height (method of sections: the extra load is carried to the supports;
//! Hibbeler, *Statics*, chapter 6). A tree fixed to the world keeps the share its world joint carried. Each tree that
//! carries extra is then checked:
//! - every member joint in it, at its load when it slept with each component grown in magnitude by `E` (force) and
//!   `E r` (moment, `r` the tree's farthest point from the joint): a bound, since the stress grows with each component's
//!   magnitude (`kn-structure`, `Section::stress`). It wakes at [`WELD_NEAR`] of the ultimate;
//! - every loaded contact on it, at its friction when it slept: a load scaled on the same contacts keeps the ratio of
//!   friction to normal force, so a contact past [`FRICTION_NEAR`] of its cone may slip under a load shared otherwise.
//!
//! A tree on an awake support, on a higher one, on nothing, or tied to others by a rope, coupling or loop joint (whose
//! share is not known statically) wakes.

use kn_articulation::JointPlace;
use kn_body::Place;
use kn_math::DVec3;
use kn_structure::JointLoad;

use super::World;
use crate::MassProperties;

/// The quickest change of mass, as a share of the body's mass a second, that leaves a sleeping tree asleep; no change
/// larger than this share in one go does (the parent agent's decision under the owner's delegation, §37).
pub(super) const QUIET_RATE: f64 = 0.01;
/// A member joint whose utilisation, bounded under the new load, reaches this wakes its group: near its strength.
const WELD_NEAR: f64 = 0.9;
/// A loaded contact pair whose friction is this share of its cone or more wakes its group.
const FRICTION_NEAR: f64 = 0.9;

/// A link's mass changed while its tree sleeps.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Reload {
    tree: usize,
    link: usize,
    /// The link's mass when its tree fell asleep, which its loads then were found with, kg.
    slept: f64,
    /// The step of its last change.
    at: u64,
}

impl World {
    /// Gives a sleeping link `mass` without waking it, if the change is slow and small ([`QUIET_RATE`]); whether it
    /// did. A rider of a composite is not changed so: its composite is split first ([`World::set_mass`]).
    pub(super) fn set_mass_quietly(&mut self, body: usize, mass: &MassProperties) -> bool {
        let Some(b) = self.bodies.get(body) else { return false };
        let (Place::Link { tree, link }, None) = (b.place, b.rider) else { return false };
        let (steps, step) = (self.steps, self.settings.step.value());
        let Some(l) = self.trees.get(tree).filter(|t| t.asleep).and_then(|t| t.links.get(link)) else { return false };
        let (before, after) = (l.mass, mass.mass.value());
        if before <= 0.0 || !after.is_finite() || after <= 0.0 {
            return false;
        }
        let kept = self.reloads.iter().position(|r| r.tree == tree && r.link == link);
        // Since its last change, or within the last step for the first.
        let since = kept.and_then(|i| self.reloads.get(i)).map_or(1, |r| steps.saturating_sub(r.at).max(1));
        let elapsed = f64::from(u32::try_from(since).unwrap_or(u32::MAX)) * step;
        if (after - before).abs() > QUIET_RATE * before * kn_math::det::min(elapsed, 1.0) {
            return false;
        }
        let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) else { return false };
        let [x, y, z] = mass.inertia.map(kn_units::KilogramMetersSquared::value);
        l.mass = after;
        l.inertia = DVec3::new(x, y, z);
        match kept.and_then(|i| self.reloads.get_mut(i)) {
            Some(r) => r.at = steps,
            None => self.reloads.push(Reload { tree, link, slept: before, at: steps }),
        }
        self.reload_due.get_or_insert(steps);
        true
    }

    /// At a step's start: forgets the changes of trees awake now, whose loads the solver finds again, and checks the
    /// rest once a sleep cadence (`span` steps) after a change.
    pub(super) fn reload_step(&mut self, span: usize) {
        if self.reloads.is_empty() {
            self.reload_due = None;
            return;
        }
        self.forget_reloads();
        let span = u64::try_from(span).unwrap_or(u64::MAX);
        if self.reload_due.is_some_and(|due| self.steps + 1 >= due.saturating_add(span)) {
            self.check_reloads();
        }
    }

    /// Forgets the changes of trees awake now: their loads are found again by the solver.
    pub(super) fn forget_reloads(&mut self) {
        let trees = &self.trees;
        self.reloads.retain(|r| trees.get(r.tree).is_some_and(|t| t.asleep));
    }

    /// The static check of every sleeping tree whose mass changed quietly (above); wakes, from outside, each tree
    /// changed whose extra load reaches a check it fails.
    pub(super) fn check_reloads(&mut self) {
        self.reload_due = None;
        self.forget_reloads();
        if self.reloads.is_empty() {
            return;
        }
        let g = self.settings.gravity;
        let gravity = g.length();
        if gravity <= 0.0 {
            return;
        }
        let up = -g / gravity;
        let extra = self.extra_loads(up, gravity);
        let failed = match extra {
            Some(extra) => extra.iter().enumerate().any(|(t, &e)| e > 0.0 && !self.holds(t, e, up)),
            None => true,
        };
        if !failed {
            return;
        }
        for r in core::mem::take(&mut self.reloads) {
            if let Some(t) = self.trees.get_mut(r.tree) {
                t.asleep = false;
                t.still_time = 0.0;
                t.poked = true;
            }
        }
        self.lone.resident = false;
        self.edits += 1;
    }

    /// Each tree's extra vertical load since it fell asleep, N, passed down from the trees changed to the sleeping
    /// trees they rest on; `None` where the load's path cannot be followed statically.
    fn extra_loads(&self, up: DVec3, gravity: f64) -> Option<Vec<f64>> {
        let n = self.trees.len();
        let h = self.impulse_step;
        if h <= 0.0 {
            return None;
        }
        let mut extra = vec![0.0; n];
        let mut weight: Vec<f64> =
            self.trees.iter().map(|t| t.links.iter().map(|l| l.mass).sum::<f64>() * gravity).collect();
        for r in &self.reloads {
            let now = self.trees.get(r.tree).and_then(|t| t.links.get(r.link)).map_or(r.slept, |l| l.mass);
            if let (Some(e), Some(w)) = (extra.get_mut(r.tree), weight.get_mut(r.tree)) {
                *e += (now - r.slept) * gravity;
                *w -= (now - r.slept) * gravity;
            }
        }
        // Each pair's vertical normal load at sleep, upper side on lower (`None`: a static body), and what each tree
        // carried from above.
        let mut rests: Vec<(usize, Option<usize>, f64)> = Vec::new();
        let mut carried = vec![0.0; n];
        for pair in self.contacts.pairs() {
            let vertical: f64 = self
                .contacts
                .points_of(pair)
                .iter()
                .map(|p| kn_math::det::max(p.lambda_n, 0.0) * p.normal.dot(up))
                .sum::<f64>()
                / h;
            let (upper, lower, w) =
                if vertical >= 0.0 { (pair.b, pair.a, vertical) } else { (pair.a, pair.b, -vertical) };
            let Some(top) = self.tree_of(upper) else { continue };
            let below = self.tree_of(lower);
            if w > 0.0 {
                rests.push((top, below, w));
                if let Some(c) = below.and_then(|b| carried.get_mut(b)) {
                    *c += w;
                }
            }
        }
        let groups = self.islands_joined(|_, _| false);
        let mut size = vec![0_usize; n];
        for &g in &groups {
            if let Some(s) = size.get_mut(g) {
                *s += 1;
            }
        }
        let height =
            |t: usize| self.trees.get(t).and_then(|t| t.links.first()).map_or(0.0, |l| l.pose.position.dot(up));
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by(|&a, &b| height(b).total_cmp(&height(a)).then(a.cmp(&b)));
        let mut done = vec![false; n];
        for t in order {
            if let Some(d) = done.get_mut(t) {
                *d = true;
            }
            let e = extra.get(t).copied().unwrap_or(0.0);
            if e == 0.0 {
                continue;
            }
            let tree = self.trees.get(t)?;
            let alone = groups.get(t).and_then(|&g| size.get(g)).is_some_and(|&s| s == 1);
            if !tree.asleep || !alone {
                return None;
            }
            // The load its supports carried: its own weight and what rested on it.
            let load = weight.get(t).copied().unwrap_or(0.0) + carried.get(t).copied().unwrap_or(0.0);
            let on_contacts: f64 = rests.iter().filter(|r| r.0 == t).map(|r| r.2).sum();
            let fixed = tree.links.first().is_some_and(|l| matches!(l.parent, kn_articulation::Parent::World(_)));
            // A free tree rests on its contacts alone; a fixed one shares with its world joint.
            let whole = if fixed { load } else { on_contacts };
            if whole <= 0.0 {
                return None;
            }
            for &(_, below, w) in rests.iter().filter(|r| r.0 == t) {
                let Some(u) = below else { continue };
                if done.get(u).copied().unwrap_or(true) || self.trees.get(u).is_none_or(|x| !x.asleep) {
                    return None;
                }
                if let Some(x) = extra.get_mut(u) {
                    *x += e * w / whole;
                }
            }
        }
        Some(extra)
    }

    /// Whether tree `t`, carrying `e` N more than when it fell asleep, holds: its member joints within [`WELD_NEAR`]
    /// and its loaded contacts within [`FRICTION_NEAR`] of their cones. `up` is against gravity.
    fn holds(&self, t: usize, e: f64, up: DVec3) -> bool {
        let Some(tree) = self.trees.get(t) else { return false };
        let bodies: Vec<usize> =
            tree.links.iter().flat_map(|l| core::iter::once(l.body).chain(l.riders.iter().map(|r| r.body))).collect();
        let mine = |b: usize| self.tree_of(b) == Some(t);
        // A pair slips as a whole: its points' friction together against their cone together (a lightly loaded corner
        // of a face sits at its own cone while the face holds).
        for pair in self.contacts.pairs().iter().filter(|p| mine(p.a) || mine(p.b)) {
            let points = self.contacts.points_of(pair);
            let friction: DVec3 = points.iter().map(kn_contact::ContactPoint::friction).sum();
            let cone: f64 = points.iter().map(|p| p.friction * kn_math::det::max(p.lambda_n, 0.0)).sum();
            if cone > 0.0 && friction.length() >= FRICTION_NEAR * cone {
                return false;
            }
        }
        for j in &self.joints {
            let on = match j.place {
                JointPlace::Tree { tree, .. } | JointPlace::Welded { tree, .. } => tree == t,
                JointPlace::Loop => mine(j.parent) || mine(j.child),
                _ => false,
            };
            let Some(member) = j.desc.member.filter(|_| on) else { continue };
            let frame = self.pose_of(j.child).compose(&kn_body::Pose::new(j.desc.anchor_child, j.desc.frame_child));
            if member.section.stress(&self.bound(j.load, e, up, &frame, &bodies), &member.material).utilisation
                >= WELD_NEAR
            {
                return false;
            }
        }
        true
    }

    /// A bound on a joint's load, given in its `frame`, when the tree of `bodies` carries a vertical load `e` more
    /// than its `load` was found with, anywhere on those bodies. The force changes by at most `−e up`, so each
    /// component is the larger in magnitude of before and after it. The moment about the joint changes by
    /// `d × (−e up)` for the point `d` it acts at, whose component along each frame axis `a` is `−e d · (up × a)`:
    /// at most `e` times the bodies' farthest reach along `up × a` from the joint (their boxes', exactly).
    fn bound(&self, load: JointLoad, e: f64, up: DVec3, frame: &kn_body::Pose, bodies: &[usize]) -> JointLoad {
        let inv = frame.rotation.inverse();
        let df = inv * (up * -e);
        let wider = |a: f64, b: f64| if a.abs() >= b.abs() { a } else { b };
        let force = DVec3::new(
            wider(load.force.x, load.force.x + df.x),
            wider(load.force.y, load.force.y + df.y),
            wider(load.force.z, load.force.z + df.z),
        );
        let reach = |axis: DVec3| {
            let s = up.cross(frame.rotation * axis);
            bodies
                .iter()
                .filter_map(|&b| {
                    let pose = self.pose_of(b);
                    let half = self.bodies.get(b)?.shape.local_half_extents();
                    let r = pose.rotation;
                    let width = half.x * (r * DVec3::X).dot(s).abs()
                        + half.y * (r * DVec3::Y).dot(s).abs()
                        + half.z * (r * DVec3::Z).dot(s).abs();
                    Some((pose.position - frame.position).dot(s).abs() + width)
                })
                .fold(0.0, kn_math::det::max)
        };
        let moment = DVec3::new(
            away(load.moment.x, e * reach(DVec3::X)),
            away(load.moment.y, e * reach(DVec3::Y)),
            away(load.moment.z, e * reach(DVec3::Z)),
        );
        JointLoad { force, moment }
    }
}

/// `v` grown in magnitude by `by`, keeping its sign.
fn away(v: f64, by: f64) -> f64 {
    if v < 0.0 { v - by } else { v + by }
}
