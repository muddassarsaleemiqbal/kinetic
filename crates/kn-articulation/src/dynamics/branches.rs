//! A free tree's Runge-Kutta step run branch by branch (the `freemotion` spike, decisions §38): Featherstone, *Rigid Body Dynamics Algorithms* (2008),
//! table 7.1, and the stages of `rk4.rs`, replayed in their original order on disjoint branches.
//!
//! Below a free root, the subtrees hanging from different root children share nothing but the root. Each stage's
//! passes therefore run per batch of adjacent root children, on the thread pool, each batch writing its own links in
//! place:
//!
//! - pass 3 of the previous stage (accelerations), then that stage's Runge-Kutta bookkeeping and the move to the next
//!   stage's state (`Transition`);
//! - forward kinematics and pass 1 (velocities, bias forces), which share the joint frame;
//! - pass 2 (articulated inertias), pushed straight into the parent, except across the cut at the root, where each
//!   root child's contribution is kept in `Batch::to_root`.
//!
//! The root then adds those contributions serially, in decreasing link order as the serial pass 2 does, and solves
//! its acceleration. Every link sees exactly the arithmetic of the serial path, in the same order, so the results are
//! bit-identical whatever the thread count (the tests below compare them field by field).
//!
//! A step that fails (a singular root inertia, or a joint rate no longer finite at its end) is rolled back to its
//! start and handed to the serial path, which fails it the same way and leaves the same scratch state.

use super::{BALL_CONDITION, invert_spatial, reduce, velocity};
use crate::joint::JointDesc;
use crate::kinematics::{child_frame, joint_transform, parent_frame, subspace};
use crate::rk4::{STAGES, dexp_inv, moved};
use crate::{Held, JointPos, Link, Parent, RootStage, Tree};
use kn_body::{Pose, Si, Sv};
use kn_math::{DQuat, DVec3, profile};
use rayon::prelude::*;

/// Links (subtree sizes summed) a batch takes before the next root child starts a new one. A smaller batch only adds
/// tasks: the slowest batch was a fifth of a stage's wall time on A-monster.
const BATCH_LINKS: usize = 28;

/// Fewer batches than this and the serial path is used.
const MIN_BATCHES: usize = 4;

struct Node<'a> {
    link: &'a mut Link,
    held: &'a [Held],
    /// The parent's index in the batch, or `None` for a child of the root.
    parent: Option<usize>,
    desc: JointDesc,
    /// The pose at the step's start, for a rollback.
    pose0: Pose,
    /// The corrected joint rate. Between stages it holds the stage's Lie displacement.
    rate: DVec3,
}

#[derive(Default)]
struct Batch<'a> {
    nodes: Vec<Node<'a>>,
    /// Each root child's articulated inertia and bias force about the root's reference point, in decreasing order.
    to_root: Vec<(Si, Sv)>,
    /// Whether every joint rate is finite after the step's last transition.
    finite: bool,
}

/// The held forces of link `index`, taken off the front of `held` (sorted by link).
fn forces<'a>(held: &mut &'a [Held], index: usize) -> &'a [Held] {
    let n = held.iter().take_while(|f| f.link == index).count();
    let (here, tail) = held.split_at(n);
    *held = tail;
    here
}

/// Node `i` and the nodes before it.
fn split<'n, 'a>(nodes: &'n mut [Node<'a>], i: usize) -> Option<(&'n mut [Node<'a>], &'n mut Node<'a>)> {
    let (prior, tail) = nodes.split_at_mut_checked(i)?;
    Some((prior, tail.first_mut()?))
}

/// The non-root links (tree index minus one) in batches of adjacent root children. A descendant may come after later
/// root children in the tree's order: it goes with its ancestor's batch, parents before children. `None` if the tree
/// is not a free root with jointed links in topological order, or has too few batches.
fn partition<'a>(links: &'a mut [Link], mut held: &'a [Held]) -> Option<Vec<Batch<'a>>> {
    let mut size = vec![1_usize; links.len() + 1];
    for (j, l) in links.iter().enumerate().rev() {
        let Parent::Link(p) = l.parent else { return None };
        if p > j || l.joint.is_none() {
            return None;
        }
        let s = *size.get(j + 1)?;
        *size.get_mut(p)? += s;
    }
    let mut batches = Vec::<Batch>::new();
    let mut loc = Vec::with_capacity(links.len());
    let mut count = 0;
    for (j, l) in links.iter_mut().enumerate() {
        let (Parent::Link(p), Some((_, desc))) = (l.parent, l.joint) else { return None };
        let (b, parent) = match p.checked_sub(1) {
            None => {
                if batches.is_empty() || count >= BATCH_LINKS {
                    batches.push(Batch { nodes: Vec::with_capacity(2 * BATCH_LINKS), ..Batch::default() });
                    count = 0;
                }
                count += *size.get(j + 1)?;
                (batches.len().checked_sub(1)?, None)
            }
            Some(k) => {
                let &(b, at) = loc.get(k)?;
                (b, Some(at))
            }
        };
        let nodes = &mut batches.get_mut(b)?.nodes;
        loc.push((b, nodes.len()));
        let held = forces(&mut held, j + 1);
        nodes.push(Node { link: l, held, parent, desc, pose0: Pose::IDENTITY, rate: DVec3::ZERO });
    }
    (held.is_empty() && batches.len() >= MIN_BATCHES).then_some(batches)
}

/// The start of a Runge-Kutta step, as `rk4_step` sets it.
fn start(l: &mut Link) {
    l.rk.q0 = Some(l.q);
    l.rk.qd0 = l.qd;
    l.rk.v_damp = None;
    l.rk.sum_qd = DVec3::ZERO;
    l.rk.sum_qdd = DVec3::ZERO;
}

/// The end of a stage for one link: its rates into the step's weighted sums, and the move to the next stage's state
/// (or, after the last, to the step's end).
#[derive(Clone, Copy)]
struct Transition {
    /// The root's reference point and acceleration at the stage just solved.
    at: DVec3,
    a: Sv,
    weight: f64,
    /// The next stage's offset times `h`, or `None` after the last stage.
    next: Option<f64>,
    h: f64,
}

impl Transition {
    /// Adds the link's stage rates to its sums and moves it on. Returns its Lie displacement.
    fn advance(self, l: &mut Link, rate: DVec3) -> DVec3 {
        let rk = &mut l.rk;
        rk.sum_qd += rate * self.weight;
        rk.sum_qdd += l.dyn_.qdd * self.weight;
        let (theta, dv) = match self.next {
            Some(t) => (rate * t, l.dyn_.qdd * t),
            None => (rk.sum_qd * self.h, rk.sum_qdd * self.h),
        };
        if let Some(q) = rk.q0 {
            l.q = moved(q, theta);
        }
        l.qd = rk.qd0 + dv;
        theta
    }
}

/// What pass 3 does after a link's acceleration.
#[derive(Clone, Copy)]
enum Tail {
    /// Moves on to the next stage.
    Advance(Transition),
    /// Keeps the free motion's end, as `integrate_free` does.
    Finish,
}

impl Batch<'_> {
    /// Pass 3 of the stage just solved, each link after its parent, then `tail`. Poses, reference points and
    /// accelerations still belong to that stage when a child reads its parent's.
    fn accelerate(&mut self, at: DVec3, a: Sv, tail: Tail) {
        for i in 0..self.nodes.len() {
            let Some((prior, n)) = split(&mut self.nodes, i) else { continue };
            let (p_at, p_a) = match n.parent {
                None => (at, a),
                Some(p) => match prior.get(p) {
                    Some(parent) => (parent.link.dyn_.at, parent.link.dyn_.a),
                    None => continue,
                },
            };
            let dy = &mut n.link.dyn_;
            let a1 = p_a.shift_motion(dy.at - p_at) + dy.c;
            dy.qdd = dy.d_solve(dy.uu - dy.u_onto(a1));
            dy.a = a1 + dy.s_mul(dy.qdd);
            match tail {
                Tail::Advance(t) => {
                    n.rate = t.advance(n.link, n.rate);
                    if t.next.is_none() {
                        self.finite &= n.link.qd.is_finite();
                    }
                }
                Tail::Finish => finish(n.link),
            }
        }
    }

    /// One stage: the previous stage's pass 3 and transition (none before the first), then this stage's forward
    /// kinematics and passes 1 and 2.
    fn evaluate(&mut self, root: &Link, g: DVec3, h: f64, previous: Option<Transition>) {
        self.finite = true;
        if let Some(t) = previous {
            self.accelerate(t.at, t.a, Tail::Advance(t));
        }
        for i in 0..self.nodes.len() {
            let Some((prior, n)) = split(&mut self.nodes, i) else { continue };
            let parent = match n.parent {
                None => root,
                Some(p) => match prior.get(p) {
                    Some(parent) => &*parent.link,
                    None => continue,
                },
            };
            let l = &mut *n.link;
            let base = parent.pose.compose(&parent_frame(&n.desc));
            let frame = base.compose(&joint_transform(l.q));
            if previous.is_some() {
                l.pose = frame.compose(&child_frame(&n.desc).inverse());
            } else {
                // The first stage reads the pose the step starts at, exactly, even where it differs from the pose
                // forward kinematics would rebuild.
                start(l);
                n.pose0 = l.pose;
            }
            let s = subspace(n.desc.kind, frame, l.pose.position);
            let vp = parent.v.shift_motion(l.pose.position - parent.dyn_.at);
            velocity(l, s, vp, base.rotation, n.held, g, (h, h));
            // A ball's rate in its parent joint frame's axes, corrected for the stage's displacement (`rk4_step`).
            n.rate =
                if matches!(l.q, JointPos::Rot(_)) { dexp_inv(n.rate, base.rotation.inverse() * l.qd) } else { l.qd };
        }
        self.to_root.clear();
        for i in (0..self.nodes.len()).rev() {
            let Some((prior, n)) = split(&mut self.nodes, i) else { continue };
            let (ia, pa) = reduce(n.link, Some(BALL_CONDITION));
            let at = n.link.dyn_.at;
            match n.parent {
                Some(p) => {
                    if let Some(parent) = prior.get_mut(p) {
                        let d = &mut parent.link.dyn_;
                        let delta = at - d.at;
                        d.ia += ia.shift(delta);
                        d.pa += pa.shift_force(delta);
                    }
                }
                None => {
                    let delta = at - root.dyn_.at;
                    self.to_root.push((ia.shift(delta), pa.shift_force(delta)));
                }
            }
        }
    }

    /// Puts every link back at the step's start (a failed step).
    fn roll_back(&mut self) {
        for n in &mut self.nodes {
            restore(n.link, n.pose0);
        }
    }
}

/// The free motion's end kept for the constraint solver. Pass 1 of the last evaluation already set `v` from the
/// same parent velocity, shift and joint rate as `refresh_velocities`, and passes 2 and 3 leave it.
fn finish(l: &mut Link) {
    l.rk.qd_free = l.qd;
    l.rk.rot_free = l.pose.rotation;
    l.rk.w_free = l.v.ang;
}

/// A link back at its Runge-Kutta step's start.
fn restore(l: &mut Link, pose: Pose) {
    if let Some(q) = l.rk.q0 {
        l.q = q;
    }
    l.qd = l.rk.qd0;
    l.pose = pose;
}

impl Tree {
    /// One whole Runge-Kutta step of `h` from the current state and the articulated quantities at its end, branch by
    /// branch: what `integrate_free` does for a single step, bit for bit. Returns `false`, with the tree at the step's
    /// start, when the tree does not suit it or the step fails; the serial path then runs the step.
    pub(crate) fn branch_step(&mut self, g: DVec3, h: f64) -> bool {
        let Some((root, links)) = self.links.split_first_mut() else { return false };
        if root.parent != Parent::Free || root.joint.is_some() || root.q != JointPos::None {
            return false;
        }
        let mut held = self.held.as_slice();
        let root_forces = forces(&mut held, 0);
        let Some(mut batches) = profile::phase("branch.plan", || partition(links, held)) else { return false };
        if profile::ENABLED {
            let links = batches.iter().map(|b| b.nodes.len()).sum::<usize>() + 1;
            profile::count("branch.links", u64::try_from(links).unwrap_or(u64::MAX));
            profile::count("branch.batches", u64::try_from(batches.len()).unwrap_or(u64::MAX));
            profile::count("branch.pool", u64::try_from(rayon::current_num_threads()).unwrap_or(u64::MAX));
        }
        start(root);
        let rs = &mut self.root_rk;
        *rs = RootStage { start: rs.start, pose0: root.pose, w0: self.root_w, v0: self.root_v, ..RootStage::default() };
        let mut previous = None;
        let mut theta = DVec3::ZERO;
        for k in 0..=STAGES.len() {
            self.root_sv = Sv::new(self.root_w, self.root_v);
            velocity(root, ([Sv::ZERO; 3], 0), self.root_sv, DQuat::IDENTITY, root_forces, g, (h, h));
            profile::phase("branch.work", || {
                batches
                    .par_iter_mut()
                    .for_each(|batch| profile::phase("branch.busy", || batch.evaluate(root, g, h, previous)));
            });
            // The serial path checks the rates once the step has ended, before its last evaluation.
            let finite = previous.is_none_or(|t: Transition| t.next.is_some())
                || (root.qd.is_finite() && batches.iter().all(|b| b.finite));
            let inv = finite.then(|| {
                profile::phase("branch.root", || {
                    for batch in batches.iter().rev() {
                        for &(ia, pa) in &batch.to_root {
                            root.dyn_.ia += ia;
                            root.dyn_.pa += pa;
                        }
                    }
                    reduce(root, Some(BALL_CONDITION));
                    invert_spatial(&root.dyn_.ia)
                })
            });
            let Some(Some(inv)) = inv else {
                for batch in &mut batches {
                    batch.roll_back();
                }
                restore(root, rs.pose0);
                self.root_w = rs.w0;
                self.root_v = rs.v0;
                return false;
            };
            self.root_ia_inv = inv;
            let a = -inv.mul_motion(root.dyn_.pa);
            root.dyn_.a = a;
            root.dyn_.qdd = DVec3::ZERO;
            let Some(&(_, weight)) = STAGES.get(k) else { break };
            let t = Transition { at: root.dyn_.at, a, weight, next: STAGES.get(k + 1).map(|s| s.0 * h), h };
            previous = Some(t);
            t.advance(root, root.qd);
            // The root's stage rates and its move, as `rk4_step` and `stage_state` make them.
            let w = dexp_inv(theta, self.root_w);
            let acc = a.lin + self.root_w.cross(self.root_v);
            rs.sum_v += self.root_v * weight;
            rs.sum_w += w * weight;
            rs.sum_a += acc * weight;
            rs.sum_alpha += a.ang * weight;
            let (v, w, acc, alpha, dt) = match t.next {
                Some(dt) => (self.root_v, w, acc, a.ang, dt),
                None => (rs.sum_v, rs.sum_w, rs.sum_a, rs.sum_alpha, h),
            };
            theta = w * dt;
            root.pose.position = rs.pose0.position + v * dt;
            root.pose.rotation = (DQuat::from_scaled_axis(theta) * rs.pose0.rotation).normalize();
            self.root_v = rs.v0 + acc * dt;
            self.root_w = rs.w0 + alpha * dt;
        }
        rs.w_free = self.root_w;
        rs.v_free = self.root_v;
        finish(root);
        let (at, a) = (root.dyn_.at, root.dyn_.a);
        profile::phase("branch.finish", || {
            batches.par_iter_mut().for_each(|batch| batch.accelerate(at, a, Tail::Finish))
        });
        #[cfg(test)]
        tests::TAKEN.with(|n| n.set(n.get() + 1));
        true
    }
}

#[cfg(test)]
mod tests;
