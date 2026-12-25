//! The static check's equilibrium (`reload.rs`): each sleeping rigid tree that carries a changed load, balanced on its
//! contacts, top down, and its welds and contacts checked with the forces found.
//!
//! **A tree's balance.** A tree takes the changes on it: its own links' weight changes, `Δm g` at their centres of
//! mass, and what the trees resting on it pass down, each at its contact point. A tree fixed to the world by a weld
//! carries them through its root weld. A free tree must carry them on the contacts it rests on, with the force and the
//! moment balanced (Hibbeler, *Statics*, 14th ed., section 5.3, the equations of equilibrium). Each contact point's
//! force changes by `δᵢ = Wᵢ (α + β × rᵢ)`, the six unknowns `α`, `β` found from the six equations: the least change
//! in the norm `Σ δᵢᵀ Wᵢ⁻¹ δᵢ`, a rigid body on springs at its contacts (the method of least work, Castigliano;
//! Timoshenko & Young, *Theory of Structures*, chapter 11), its tangential springs `μ²` of its normal one, so a
//! frictionless point takes no tangential load. Where the supports determine the forces (two lines of support along a
//! plank, a ladder on a frictionless wall), this is exact; where they do not, it is one admissible answer. The tree
//! holds if no point's normal force turns to a pull (the load's resultant has left its supports: it tips), every
//! pair's friction stays under [`FRICTION_NEAR`] of its cone, and every member weld under [`WELD_NEAR`] of its
//! strength with its load changed by exactly the changes on its child's side. Each support point's change passes, as
//! its reaction, to the sleeping tree below it.
//!
//! The changes are added to the impulses the solver left when the tree fell asleep, so the check is linear about that
//! state; [`CAP`] bounds how far from it a tree's load may go.

use kn_articulation::{JointKind, JointPlace, Parent};
use kn_math::{DMat3, DVec3};
use kn_structure::JointLoad;

use super::{CAP, FRICTION_NEAR, WELD_NEAR};
use crate::world::World;

/// A force on one of a tree's bodies, world.
#[derive(Clone, Copy, Debug)]
pub(super) struct Push {
    pub body: usize,
    pub at: DVec3,
    pub force: DVec3,
}

/// A loaded contact point a tree rests on.
#[derive(Clone, Copy, Debug)]
struct Support {
    /// Its pair, its body on the tree's side and on the other side, and the tree on the other side.
    pair: usize,
    body: usize,
    other: usize,
    below: Option<usize>,
    at: DVec3,
    /// Out of the support, into the tree.
    normal: DVec3,
    /// Its force on the tree when the tree fell asleep.
    force: DVec3,
    mu: f64,
}

/// The cross-product matrix: `cross(r) v = r × v`.
fn cross(r: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, r.z, -r.y), DVec3::new(-r.z, 0.0, r.x), DVec3::new(r.y, -r.x, 0.0))
}

/// Adds `m` into the 6×6 row-major `k` at `(row, col)`.
fn put(k: &mut [f64; 36], row: usize, col: usize, m: DMat3) {
    for i in 0..3 {
        for j in 0..3 {
            if let Some(x) = k.get_mut((row + i) * 6 + col + j) {
                *x += m.col(j)[i];
            }
        }
    }
}

impl World {
    /// Whether every sleeping tree carrying a changed load holds with it (above); `false` where a load's path
    /// cannot be followed statically (a support awake, a tree not rigid, tied to others or past [`CAP`]).
    pub(super) fn group_holds(&self) -> bool {
        let g = self.settings.gravity;
        let gravity = g.length();
        if gravity <= 0.0 || self.impulse_step <= 0.0 {
            return false;
        }
        let up = -g / gravity;
        let n = self.trees.len();
        let mut pushes: Vec<Vec<Push>> = vec![Vec::new(); n];
        let mut changed = vec![0.0; n];
        for r in &self.reloads {
            let Some(l) = self.trees.get(r.tree).and_then(|t| t.links.get(r.link)) else { return false };
            let dm = l.mass - r.slept;
            if let (Some(p), Some(c)) = (pushes.get_mut(r.tree), changed.get_mut(r.tree)) {
                p.push(Push { body: l.body, at: l.pose.position, force: g * dm });
                *c += dm;
            }
        }
        let groups = self.islands_joined(|_, _| false);
        let mut size = vec![0_usize; n];
        for &k in &groups {
            if let Some(s) = size.get_mut(k) {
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
            let mine = pushes.get_mut(t).map(core::mem::take).unwrap_or_default();
            if mine.is_empty() {
                continue;
            }
            let alone = groups.get(t).and_then(|&k| size.get(k)).is_some_and(|&s| s == 1);
            let own = changed.get(t).copied().unwrap_or(0.0);
            let Some(passed) = (alone).then(|| self.tree_holds(t, &mine, own, up, &done)).flatten() else {
                return false;
            };
            for (below, push) in passed {
                if let Some(p) = pushes.get_mut(below) {
                    p.push(push);
                }
            }
        }
        true
    }

    /// Whether tree `t` holds with the changes `pushes` on it (its own links' mass changed by `own` kg of them):
    /// the reactions it passes to the trees below, or `None` if it fails or its path cannot be followed.
    fn tree_holds(&self, t: usize, pushes: &[Push], own: f64, up: DVec3, done: &[bool]) -> Option<Vec<(usize, Push)>> {
        let tree = self.trees.get(t).filter(|t| t.asleep)?;
        let root = tree.links.first()?;
        let fixed = match (&root.parent, &root.joint) {
            (Parent::Free, _) => false,
            (Parent::World(_), Some((_, d))) if d.kind == JointKind::Fixed => true,
            _ => return None,
        };
        // Rigid: every joint in it a weld, none closing a loop on it.
        if tree.links.iter().skip(1).any(|l| l.joint.as_ref().is_none_or(|(_, d)| d.kind != JointKind::Fixed)) {
            return None;
        }
        if self.joints.iter().any(|j| {
            j.place == JointPlace::Loop && (self.tree_of(j.parent) == Some(t) || self.tree_of(j.child) == Some(t))
        }) {
            return None;
        }
        let (supports, carried) = self.supports(t, up, done)?;
        // The cap: how far its load may go from where it slept.
        let weight = (tree.links.iter().map(|l| l.mass).sum::<f64>() - own) * self.settings.gravity.length();
        let change: f64 = pushes.iter().map(|p| p.force.length()).sum();
        if change > CAP * (weight + carried) {
            return None;
        }
        if fixed {
            // Its root weld carries it all; a fixed tree also resting on contacts shares between them statically
            // indeterminately: not followed.
            if !supports.is_empty() {
                return None;
            }
            return self.members_hold(t, pushes).then(Vec::new);
        }
        let delta = balance(&supports, pushes)?;
        let mut all: Vec<Push> = pushes.to_vec();
        let mut passed = Vec::new();
        for (s, &d) in supports.iter().zip(&delta) {
            if (s.force + d).dot(s.normal) < 0.0 {
                return None;
            }
            all.push(Push { body: s.body, at: s.at, force: d });
            if let Some(below) = s.below {
                passed.push((below, Push { body: s.other, at: s.at, force: -d }));
            }
        }
        // A pair slips as a whole: its points' friction together against their cone together (a lightly loaded
        // corner of a face sits at its own cone while the face holds).
        let mut k = 0;
        while let Some(first) = supports.get(k) {
            let (mut friction, mut cone) = (DVec3::ZERO, 0.0);
            while let (Some(s), Some(&d)) = (supports.get(k), delta.get(k)) {
                if s.pair != first.pair {
                    break;
                }
                let f = s.force + d;
                let normal = f.dot(s.normal);
                friction += f - s.normal * normal;
                cone += s.mu * normal;
                k += 1;
            }
            if cone > 0.0 && friction.length() >= FRICTION_NEAR * cone {
                return None;
            }
        }
        self.members_hold(t, &all).then_some(passed)
    }

    /// Tree `t`'s loaded contact points on what it rests on, in pair order, and the force (N) the trees resting on
    /// it pressed on it with when it slept; `None` if a support is awake, or a tree on it or under it is out of the
    /// top-down order.
    fn supports(&self, t: usize, up: DVec3, done: &[bool]) -> Option<(Vec<Support>, f64)> {
        let h = self.impulse_step;
        let mut supports = Vec::new();
        let mut carried = 0.0;
        for (k, pair) in self.contacts.pairs().iter().enumerate() {
            let (ta, tb) = (self.tree_of(pair.a), self.tree_of(pair.b));
            let (sign, body, other, below) = match (ta == Some(t), tb == Some(t)) {
                (true, false) => (-1.0, pair.a, pair.b, tb),
                (false, true) => (1.0, pair.b, pair.a, ta),
                _ => continue,
            };
            let pose = self.pose_of(body);
            let points: Vec<_> = self
                .contacts
                .points_of(pair)
                .iter()
                .filter(|p| p.lambda_n > 0.0)
                .map(|p| {
                    let local = if sign > 0.0 { p.local_b } else { p.local_a };
                    (
                        pose.transform_point(local),
                        p.normal * sign,
                        (p.normal * p.lambda_n + p.friction()) * sign / h,
                        p.friction,
                    )
                })
                .collect();
            let total: DVec3 = points.iter().map(|p| p.2).sum();
            if points.is_empty() {
                continue;
            }
            if let Some(o) = below {
                if self.trees.get(o).is_none_or(|x| !x.asleep) {
                    return None;
                }
                // Pressed down on by it: it rests on this tree, and passed its changes before.
                if total.dot(up) < 0.0 {
                    if !done.get(o).copied().unwrap_or(false) {
                        return None;
                    }
                    carried += total.length();
                    continue;
                }
                if done.get(o).copied().unwrap_or(true) {
                    return None;
                }
            }
            for (at, normal, force, mu) in points {
                supports.push(Support { pair: k, body, other, below, at, normal, force, mu });
            }
        }
        Some((supports, carried))
    }

    /// Whether every member weld on tree `t` stays under [`WELD_NEAR`] of its strength with the changes `pushes`.
    fn members_hold(&self, t: usize, pushes: &[Push]) -> bool {
        let edges = self.tree_joints(t);
        edges.iter().all(|&(i, _, _)| {
            let Some(desc) = self.joints.get(i).map(|j| &j.desc) else { return true };
            let Some(member) = desc.member else { return true };
            self.changed_load(i, &edges, pushes).is_some_and(|load| {
                member.section.stress(&desc.on_member(&load), &member.material).utilisation < WELD_NEAR
            })
        })
    }

    /// Tree `t`'s joints: (index, parent body, child body).
    pub(super) fn tree_joints(&self, t: usize) -> Vec<(usize, usize, usize)> {
        self.joints
            .iter()
            .enumerate()
            .filter(|(_, j)| matches!(j.place, JointPlace::Tree { tree, .. } | JointPlace::Welded { tree, .. } if tree == t))
            .map(|(i, j)| (i, j.parent, j.child))
            .collect()
    }

    /// Joint `i`'s load (in its frame, on its child) with the changes `pushes` on its tree, whose joints are `edges`:
    /// it changes by minus the changes on the bodies on its child's side, force and moment about the joint (the
    /// child side's equilibrium).
    pub(super) fn changed_load(&self, i: usize, edges: &[(usize, usize, usize)], pushes: &[Push]) -> Option<JointLoad> {
        let j = self.joints.get(i)?;
        // The bodies on the child's side: reached from the child without this joint.
        let mut side = vec![j.child];
        let mut k = 0;
        while let Some(&b) = side.get(k) {
            for &(e, p, c) in edges {
                let next = if p == b {
                    c
                } else if c == b {
                    p
                } else {
                    continue;
                };
                if e != i && !side.contains(&next) {
                    side.push(next);
                }
            }
            k += 1;
        }
        let frame = self.pose_of(j.child).compose(&kn_body::Pose::new(j.desc.anchor_child, j.desc.frame_child));
        let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
        for p in pushes.iter().filter(|p| side.contains(&p.body)) {
            force -= p.force;
            moment -= (p.at - frame.position).cross(p.force);
        }
        let inv = frame.rotation.inverse();
        Some(JointLoad { force: j.load.force + inv * force, moment: j.load.moment + inv * moment })
    }
}

/// The change at each support point that balances the changes `pushes` on a free tree (the module documentation);
/// `None` if no change of these points can (the points on one line and a moment about it, or none loaded).
fn balance(supports: &[Support], pushes: &[Push]) -> Option<Vec<DVec3>> {
    let origin = supports.first()?.at;
    let force: DVec3 = pushes.iter().map(|p| p.force).sum();
    let moment: DVec3 = pushes.iter().map(|p| (p.at - origin).cross(p.force)).sum();
    let weights: Vec<DMat3> = supports
        .iter()
        .map(|s| {
            let nn = DMat3::from_cols(s.normal * s.normal.x, s.normal * s.normal.y, s.normal * s.normal.z);
            nn + (DMat3::IDENTITY - nn) * (s.mu * s.mu)
        })
        .collect();
    let mut k = [0.0; 36];
    for (s, &w) in supports.iter().zip(&weights) {
        let r = cross(s.at - origin);
        put(&mut k, 0, 0, w);
        put(&mut k, 0, 3, -(w * r));
        put(&mut k, 3, 0, r * w);
        put(&mut k, 3, 3, -(r * w * r));
    }
    let mut x = [-force.x, -force.y, -force.z, -moment.x, -moment.y, -moment.z];
    let reference: Vec<f64> = (0..6).map(|i| k.get(i * 7).copied().unwrap_or(0.0)).collect();
    if !kn_constraint::solve_symmetric(&mut k, &mut x, &reference, 6) {
        return None;
    }
    let [a0, a1, a2, b0, b1, b2] = x;
    let (alpha, beta) = (DVec3::new(a0, a1, a2), DVec3::new(b0, b1, b2));
    let delta: Vec<DVec3> =
        supports.iter().zip(&weights).map(|(s, &w)| w * (alpha + beta.cross(s.at - origin))).collect();
    // Balanced, or the points cannot carry it.
    let reach = supports.iter().map(|s| (s.at - origin).length()).fold(0.0, kn_math::det::max);
    let (mut f, mut m) = (force, moment);
    for (s, d) in supports.iter().zip(&delta) {
        f += *d;
        m += (s.at - origin).cross(*d);
    }
    let scale = force.length() + moment.length() / kn_math::det::max(reach, 1e-3);
    (f.length() + m.length() / kn_math::det::max(reach, 1e-3) <= 1e-6 * scale).then_some(delta)
}
