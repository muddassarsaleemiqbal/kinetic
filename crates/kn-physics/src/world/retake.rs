//! A step solved again for what a break in it can reach, and for nothing else (`struck.rs`; decisions §1510).
//!
//! Bodies that no contact point, joint, coupling, rope or row joins, one by one, cannot tell of one another within a
//! step. So a step taken again without a broken member comes out as it was for all but the bodies joined so to the two
//! that the member held. The rest sleeps through the second solve, and is then put back as the first left it.

use kn_articulation::JointPlace;
use kn_contact::ContactSet;
use kn_math::profile;

use super::World;

impl World {
    /// Solves the step again from `before`, its broken members `struck` gone, for what they can reach, and puts the rest
    /// back as it stands: the solve just read back.
    pub(super) fn solve_again(&mut self, before: &mut Self, struck: &[usize], sleeps: bool) {
        profile::phase("retake.ready", || {
            before.merge_marked();
            before.lone.roster.forget();
            before.scene().call_roster();
            before.find_kicks();
        });
        profile::phase("retake.detect", || before.detect_contacts());
        let ours = profile::phase("retake.reach", || before.reached(struck, &self.contacts));
        let mut again = profile::phase("retake.clone", || before.clone());
        for (t, _) in again.trees.iter_mut().zip(&ours).filter(|(_, ours)| !**ours) {
            t.asleep = true;
        }
        if profile::ENABLED {
            let links = |all: bool| {
                let awake = before.trees.iter().zip(&ours).filter(|(t, ours)| !t.asleep && (all || **ours));
                u64::try_from(awake.map(|(t, _)| t.links.len()).sum::<usize>()).unwrap_or(0)
            };
            profile::count("retake: steps taken again", 1);
            profile::count("retake: links awake", links(true));
            profile::count("retake: links solved again", links(false));
        }
        profile::phase("retake.solve", || {
            again.solve_step(true);
            again.read_back(sleeps);
        });
        if ours.iter().any(|o| !o) {
            profile::phase("retake.put_back", || again.put_back(&ours, self));
        }
        *self = again;
    }

    /// Which trees the break of the members `struck` can reach within the step: those joined to either body such a member
    /// held by contact points, of this world's or of `earlier`, joints, couplings, ropes and rows.
    fn reached(&self, struck: &[usize], earlier: &ContactSet) -> Vec<bool> {
        let held = self.islands_joined(|_, _| false);
        let mut sets = kn_math::UnionFind::new(held.len());
        for (t, &with) in held.iter().enumerate() {
            sets.join(t, with);
        }
        for pair in self.contacts.pairs().iter().chain(earlier.pairs()) {
            if let (Some(a), Some(b)) = (self.tree_of(pair.a), self.tree_of(pair.b)) {
                sets.join(a, b);
            }
        }
        let mut from = Vec::new();
        for j in struck.iter().filter_map(|&ji| self.joints.get(ji)) {
            from.extend([j.parent, j.child].into_iter().filter_map(|b| self.tree_of(b)));
        }
        let mut roots: Vec<usize> = from.into_iter().map(|t| sets.find(t)).collect();
        roots.sort_unstable();
        roots.dedup();
        (0..held.len()).map(|t| roots.binary_search(&sets.find(t)).is_ok()).collect()
    }

    /// Puts all that is not on the trees `ours` as `first` has it, the step's first solve: its trees and joints, its
    /// contacts, couplings, ropes and rows with the impulses they hold.
    fn put_back(&mut self, ours: &[bool], first: &mut Self) {
        // The impulses kept are all read by one substep's length.
        self.rescale_impulses(first.impulse_step);
        self.keep_over(first.impulse_step);
        (self.substeps_now, self.contact_scale) = (first.substeps_now, first.contact_scale);
        self.faults = self.faults.max(first.faults);
        self.unsettled = self.unsettled.max(first.unsettled);
        let mine = |t: usize| ours.get(t).copied().unwrap_or(true);
        for ji in 0..first.joints.len() {
            if !self.joint_trees(ji).into_iter().any(mine)
                && let (Some(j), Some(k)) = (self.joints.get_mut(ji), first.joints.get_mut(ji))
            {
                core::mem::swap(j, k);
            }
        }
        for ci in 0..first.couplings.len() {
            if !self.coupling_trees(ci).into_iter().any(mine)
                && let (Some(c), Some(k)) = (self.couplings.get_mut(ci), first.couplings.get_mut(ci))
            {
                core::mem::swap(c, k);
            }
        }
        for ei in 0..first.externals.len() {
            if !self.external_trees(ei).into_iter().any(mine)
                && let (Some(e), Some(k)) = (self.externals.get_mut(ei), first.externals.get_mut(ei))
            {
                core::mem::swap(e, k);
            }
        }
        for ri in 0..first.ropes.len() {
            let trees: Vec<usize> = self
                .ropes
                .get(ri)
                .map_or(Vec::new(), |r| r.nodes.iter().filter_map(|n| self.tree_of(n.body)).collect());
            if !trees.into_iter().any(mine)
                && let (Some(r), Some(k)) = (self.ropes.get_mut(ri), first.ropes.get_mut(ri))
            {
                core::mem::swap(r, k);
            }
        }
        let reached = |w: &Self, b: usize| w.tree_of(b).is_some_and(mine);
        for b in 0..first.pressed.len() {
            if !reached(self, b) {
                if self.pressed.len() <= b {
                    self.pressed.resize(b + 1, super::loaded::Pressed::default());
                }
                if let (Some(p), Some(k)) = (self.pressed.get_mut(b), first.pressed.get(b)) {
                    *p = *k;
                }
            }
        }
        let mut contacts = core::mem::take(&mut self.contacts);
        contacts.retain(|a, b| reached(self, a) || reached(self, b));
        first.contacts.retain(|a, b| !(reached(self, a) || reached(self, b)));
        self.contacts = contacts.merged(&first.contacts, Some).unwrap_or(contacts);
        for (ti, (t, k)) in self.trees.iter_mut().zip(&mut first.trees).enumerate() {
            if !mine(ti) {
                core::mem::swap(t, k);
            }
        }
        // The locked joints' friction by the loads put back.
        self.rub_bearings();
        // Neither the packed bodies nor the contact search's lists know of what was put back.
        (self.lone.planned, self.lone.resident, self.planned) = (false, false, None);
        self.contacts_unread = true;
        self.forget_schedule();
    }

    /// The trees a coupling's joints are in.
    fn coupling_trees(&self, ci: usize) -> Vec<usize> {
        let Some(c) = self.couplings.get(ci) else { return Vec::new() };
        let tree = |ji: usize| match self.joints.get(ji).map(|j| j.place) {
            Some(JointPlace::Tree { tree, .. }) => Some(tree),
            _ => None,
        };
        c.terms.iter().filter_map(|&(ji, _)| tree(ji)).collect()
    }
}
