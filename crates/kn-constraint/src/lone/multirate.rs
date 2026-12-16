//! Finer substeps for the few bodies that need them, the rest of the world stepped once.
//!
//! A body in contact that turns more than `MAX_TURN` in a substep needs finer substeps, as its contacts' rows are
//! taken at each substep's start (`kn-physics`, `world/step.rs`); split for a few spinning fragments, a collapsing
//! structure's every body took two to four substeps a step (decisions §64). Here a step the packed solver has to
//! itself is taken in two parts: the whole world in the settings' one substep, the fast bodies with it; then the
//! fast bodies and the bodies around them again from the step's start, in as many substeps as the fast bodies' turn
//! needs (below). This is multirate integration (Gear and Wells, "Multirate linear multistep
//! methods", *BIT* 24, 1984), the fast part taken with the slow part's motion over the step, as in partitioned
//! staggered schemes for coupled systems (Felippa, Park and Farhat, "Partitioned analysis of coupled mechanical
//! systems", *Computer Methods in Applied Mechanics and Engineering* 190, 2001).
//!
//! **The boundary.** The fast bodies' neighbours take the fine substeps with them, so that the fast bodies meet them
//! at their own masses. The bodies beyond those take the fine substeps too, also at their own masses, but with their
//! other constraints (those with no side among the fast bodies and their neighbours) held at what the first part
//! found for them, given over the step as a steady force: coupled across that boundary explicitly, as a staggered
//! partitioned scheme couples its parts (Felippa, Park and Farhat, 2001, section 4). What those constraints gave
//! the bodies beyond them is what the first part gave, so the step keeps its momentum. No body is met as one that
//! cannot move: a light body met so by a heavy one is flung (decisions §48, the sleeper met as a wall), and a rule
//! that took into the fine substeps every neighbour easier to move than the body it meets took most of a collapsing
//! structure (decisions §66). Where the bodies that take the fine substeps come to half the packed bodies, the
//! whole step is split as before: as cheap, with no boundary.

use std::collections::BTreeMap;

use kn_body::{BodyEntry, Sv};
use kn_math::DVec3;

use super::bundle::MAX_POINTS;
use super::state::{BodyMass, BodyState};
use super::wide::LANES;
use super::{Lone, STILL};
use crate::Scene;
use crate::view::View;

/// The bodies that take a step's finer substeps, as the packed solver numbers them, found by
/// [`Scene::lone_fast_set`].
#[derive(Debug)]
pub struct FastSet {
    /// Whether each packed body is fast or a fast body's neighbour: whether its constraints all take the fine
    /// substeps.
    fast: Vec<bool>,
    /// Those bodies and the bodies beyond them, in order.
    members: Vec<usize>,
}

impl FastSet {
    /// How many bodies the fine substeps take.
    #[must_use]
    pub fn len(&self) -> usize {
        self.members.len()
    }

    /// Whether it takes none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.members.is_empty()
    }
}

/// Each packed side's spatial impulse, about its centre of mass at the substep's start, from the constraints of
/// `lone` with a side among `fast` (all of them if `fast` is empty), by `(packed body, rider)`: what
/// `rider_impulses` finds for composites, for every side.
fn impulses(lone: &Lone, bodies: &[BodyEntry], fast: &[bool], out: &mut BTreeMap<(usize, Option<usize>), Sv>) {
    let is_fast = |i: u32| fast.is_empty() || usize::try_from(i).ok().and_then(|i| fast.get(i)).copied() == Some(true);
    for (c, cold) in lone.bundles.iter().zip(&lone.lanes) {
        let (n, [t1, t2]) = (c.n.lanes(), c.t.map(|t| t.lanes()));
        for (lane, ((&a, &b), &[body_a, body_b])) in c.a.iter().zip(&c.b).zip(&cold.bodies).enumerate() {
            if !(is_fast(a) || is_fast(b)) || (a == STILL && b == STILL) {
                continue;
            }
            let count = c.count.get(lane).and_then(|&k| usize::try_from(k).ok()).unwrap_or(0).min(MAX_POINTS);
            let (Some(&n), Some(&t1), Some(&t2)) = (n.get(lane), t1.get(lane), t2.get(lane)) else { continue };
            let world = |v: DVec3| n * v.x + t1 * v.y + t2 * v.z;
            for (packed, body, sign, b_side) in [(a, body_a, -1.0, false), (b, body_b, 1.0, true)] {
                let Some(i) = (packed != STILL).then(|| usize::try_from(packed).ok()).flatten() else { continue };
                let rider =
                    usize::try_from(body).ok().and_then(|e| bodies.get(e)).and_then(|e| e.rider).map(|r| r.index);
                let mut total = Sv::ZERO;
                for q in c.points.iter().take(count) {
                    let [l0, l1, l2] = q.lambda.map(|w| w.lane(lane));
                    let j = world(DVec3::new(l0, l1, l2)) * sign;
                    let arm = if b_side { q.rb } else { q.ra }.lanes().get(lane).copied().map_or(DVec3::ZERO, world);
                    total += Sv::new(arm.cross(j), j);
                }
                *out.entry((i, rider)).or_insert(Sv::ZERO) += total;
            }
        }
    }
}

impl Scene<'_> {
    /// The fast bodies (the packed bodies of `trees`), their neighbours and the bodies beyond those, or `None` where
    /// the whole step is to be split: the general solver or a rope has a part in it, the settings take more than one
    /// substep, a fast body is not packed, or those bodies come to half the packed bodies.
    #[must_use]
    pub fn lone_fast_set(&self, trees: &[usize]) -> Option<FastSet> {
        let lone = &*self.lone;
        if self.settings.substeps > 1 || !self.lone_alone() || trees.is_empty() {
            return None;
        }
        let total = lone.trees.len();
        let mut fast = vec![false; total];
        for &t in trees {
            let i = usize::try_from(*lone.index.get(t)?).ok()?;
            *fast.get_mut(i)? = true;
        }
        let at = |i: u32| usize::try_from(i).ok().filter(|&i| i < total);
        // The fast bodies' neighbours take the fine substeps with them, so that each meets the other at its own mass.
        let spinning = fast.clone();
        for h in &lone.heads {
            if let (Some(a), Some(b)) = (at(h.a), at(h.b))
                && spinning.get(a).copied().unwrap_or(false) != spinning.get(b).copied().unwrap_or(false)
            {
                *fast.get_mut(a)? = true;
                *fast.get_mut(b)? = true;
            }
        }
        let mut member = fast.clone();
        for h in &lone.heads {
            if let (Some(a), Some(b)) = (at(h.a), at(h.b))
                && (fast.get(a) == Some(&true) || fast.get(b) == Some(&true))
            {
                *member.get_mut(a)? = true;
                *member.get_mut(b)? = true;
            }
        }
        let members: Vec<usize> = member.iter().enumerate().filter(|(_, m)| **m).map(|(i, _)| i).collect();
        let roped = |i: usize| u32::try_from(i).is_ok_and(|i| lone.ropes.iter().any(|r| r.a == i || r.b == i));
        if members.len() * 2 > total || members.iter().any(|&i| roped(i)) {
            return None;
        }
        Some(FastSet { fast, members })
    }

    /// The step in two parts (the module's doc): the whole world in its one substep, then `set`'s bodies again in
    /// `n` substeps, their contacts' frequency scaled by `scale` ([`Scene::contact_scale`]). Leaves the substep
    /// count at one, for the step's readout, with the fast bodies' contact impulses and their composites' welds'
    /// readout made up to a step of one substep (`Lone::fine`, `Lone::adjust`).
    pub fn lone_multirate(&mut self, set: &FastSet, n: usize, scale: f64) {
        self.substeps_now = 1;
        self.lone_steps(1);
        let mut coarse = BTreeMap::new();
        impulses(self.lone, self.bodies, &set.fast, &mut coarse);
        let mut whole = BTreeMap::new();
        let member = {
            let mut m = vec![false; set.fast.len()];
            set.members.iter().for_each(|&i| m.get_mut(i).into_iter().for_each(|m| *m = true));
            m
        };
        impulses(self.lone, self.bodies, &member, &mut whole);
        let rate = 1.0 / self.substep();
        let trees: Vec<usize> = set.members.iter().filter_map(|&i| self.lone.trees.get(i).copied()).collect();
        let fast_here: Vec<bool> = set.members.iter().map(|&i| set.fast.get(i).copied().unwrap_or(false)).collect();
        let mut fine_lone = self.plan_fast(&trees, &fast_here);
        for ((&i, &t), &fast) in set.members.iter().zip(&trees).zip(&fast_here) {
            let (mut m, s) = self
                .trees
                .get(t)
                .map_or_else(|| (BodyMass::still(), BodyState::default()), |t| (BodyMass::of(t), BodyState::of(t)));
            if !fast {
                // A body beyond: its constraints the fine substeps leave out, as the first part found them, as a
                // steady force over the step.
                let sum = |map: &BTreeMap<_, Sv>| {
                    map.range((i, None)..=(i, Some(usize::MAX))).fold(Sv::ZERO, |sum, (_, &j)| sum + j)
                };
                let other = sum(&whole) - sum(&coarse);
                m.force += other.lin * rate;
                m.torque += other.ang * rate;
            }
            fine_lone.mass.push(m);
            fine_lone.state.push(s);
        }
        // Their kept impulses are a substep's of the step: the fine substeps' are an `n`th of it.
        let share = 1.0 / f64::from(u32::try_from(n).unwrap_or(1));
        for h in &fine_lone.heads {
            for p in self.contacts.points_mut().get_mut(h.first..h.first + h.count).unwrap_or(&mut []) {
                p.lambda_n *= share;
                p.lambda_t = p.lambda_t.map(|t| t * share);
            }
        }
        let mut main = core::mem::replace(self.lone, fine_lone);
        let whole_scale = self.contact_scale;
        (self.substeps_now, self.contact_scale) = (n, scale);
        let mut fine = BTreeMap::new();
        for k in 0..n {
            self.lone_substep(k == 0);
            impulses(self.lone, self.bodies, &[], &mut fine);
        }
        let fine_lone = core::mem::replace(self.lone, core::mem::take(&mut main));
        (self.substeps_now, self.contact_scale) = (1, whole_scale);
        self.take_fine(&fine_lone, set, n);
        // What the fine substeps' impulses differ from the first part's, on each composite's riders: their welds'
        // readout's.
        let mut adjust = Vec::new();
        for ((fi, rider), total) in fine {
            let Some(&i) = set.members.get(fi) else { continue };
            if let (Some(r), Some(&t)) = (rider, self.lone.trees.get(i)) {
                adjust.push((t, Some(r), total - coarse.get(&(i, rider)).copied().unwrap_or(Sv::ZERO)));
            }
        }
        adjust.sort_by_key(|&(t, r, _)| (t, r));
        self.lone.adjust = adjust;
    }

    /// The fine substeps' results into the step's packed state: each body's velocities and its displacement over the
    /// step, and its contact points' impulses as a substep of the step keeps them.
    fn take_fine(&mut self, fine: &Lone, set: &FastSet, n: usize) {
        let whole = f64::from(u32::try_from(n).unwrap_or(1));
        for (fi, &i) in set.members.iter().enumerate() {
            let (Some(fs), Some(fm), Some(s), Some(m)) =
                (fine.state.get(fi), fine.mass.get(fi), self.lone.state.get(i), self.lone.mass.get(i))
            else {
                continue;
            };
            let (end, start) = (fs.pose(fm), m.start());
            s.v.set(fs.v.get());
            s.w.set(fs.w.get());
            s.dp.set(end.position - start.position);
            s.dth.set(kn_math::rotation_vector(end.rotation * start.rotation.inverse()));
            if fm.frozen() {
                m.freeze();
            }
        }
        let mut kept = Vec::new();
        for h in &fine.heads {
            for p in h.first..h.first + h.count.min(MAX_POINTS) {
                let Some(slot) =
                    fine.slots.get(p).and_then(|&s| (s != STILL).then(|| usize::try_from(s).ok()).flatten())
                else {
                    continue;
                };
                let (bundle, lane, k) = (slot / (LANES * MAX_POINTS), slot / MAX_POINTS % LANES, slot % MAX_POINTS);
                if let Some((ln, lt)) = fine.bundles.get(bundle).and_then(|c| c.impulses(lane, k)) {
                    kept.push((p, ln * whole, lt.map(|t| t * whole)));
                }
            }
        }
        self.lone.fine = kept;
    }
}
