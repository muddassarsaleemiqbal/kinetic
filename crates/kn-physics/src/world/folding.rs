//! Jointed bodies that touch each other away from their joint: a tractor and its trailer.
//!
//! Two bodies a joint joins never collide (`World::jointed`), since a hinge's knuckles or a ball in its socket lie
//! inside each other as built. But a truck folded on its fifth wheel strikes its own cab with the trailer's corner, and
//! a car reversed too far its bumper with the drawbar: the jack-knife is a contact, not a stop of the coupling
//! (`docs/PLAN.md` §17.6a). A joint that folds keeps its bodies (and what is welded to them) from touching only within
//! a radius of its anchor, the room the coupling itself fills; past it their shapes meet as any two bodies'.
//!
//! The radius is also what keeps such a contact well posed: one near the joint is held along its normal by the joint
//! itself and answers with a cancelling sum's rounding (`detect.rs`, `may_touch`), while one at a lever of a metre
//! turns the bodies about the joint.

use kn_articulation::{JointPlace, Parent};
use kn_units::Meters;

use super::{JointId, World};

/// A link by its tree, or a body that is no tree's link: what a body is welded to.
type Weld = (Option<(usize, usize)>, usize);

impl World {
    /// Lets the two bodies a joint joins, and those welded to them, touch each other wherever they meet farther than
    /// `clear` from the joint's anchor, or keeps them apart everywhere again (`None`, as every joint starts). Returns
    /// `false`, changing nothing, for a joint that is not in this world or broken, or a radius that is not finite and
    /// positive (counted, [`World::refused`]).
    pub fn set_joint_folding(&mut self, joint: JointId, clear: Option<Meters>) -> bool {
        let ji = self.joint_at(joint);
        let sound = clear.is_none_or(|c| c.value().is_finite() && c.value() > 0.0);
        if !sound || self.joints.get(ji).is_none_or(|j| j.place == JointPlace::Broken) {
            self.refused += 1;
            return false;
        }
        match clear {
            Some(c) => self.folding.insert(ji, c.value()),
            None => self.folding.remove(&ji),
        };
        // The pairs it kept or let touch are looked for afresh.
        self.edits += 1;
        if clear.is_some() {
            self.fold_contacts();
        } else {
            let pairs: Vec<(usize, usize)> = self.contacts.pairs().iter().map(|p| (p.a, p.b)).collect();
            let gone: Vec<(usize, usize)> = pairs.into_iter().filter(|&p| !self.collidable(p)).collect();
            self.contacts.retain(|a, b| gone.binary_search(&(a, b)).is_err());
        }
        self.wake_joint(ji);
        true
    }

    /// How near a folding joint its bodies do not touch ([`World::set_joint_folding`]).
    #[must_use]
    pub fn joint_folding(&self, joint: JointId) -> Option<Meters> {
        self.folding.get(&self.joint_at(joint)).copied().map(Meters::new)
    }

    /// Whether a joint keeps the bodies of `pair` (lower first) apart everywhere.
    pub(super) fn joined_shut(&self, pair: (usize, usize)) -> bool {
        self.jointed.binary_search(&pair).is_ok() && !self.folds(pair)
    }

    /// The jointed pairs kept apart everywhere, sorted, when some fold; `None` when `jointed` says it all.
    pub(super) fn shut_pairs(&self) -> Option<Vec<(usize, usize)>> {
        (!self.folding.is_empty()).then(|| self.jointed.iter().copied().filter(|&p| !self.folds(p)).collect())
    }

    /// Whether `pair` is the two bodies of a folding joint.
    fn folds(&self, pair: (usize, usize)) -> bool {
        self.folding
            .keys()
            .filter_map(|&j| self.joints.get(j))
            .any(|j| (j.parent.min(j.child), j.parent.max(j.child)) == pair)
    }

    /// Whether the link `link` of `tree` hangs on its parent by a folding joint.
    pub(super) fn hangs_folding(&self, tree: usize, link: usize) -> bool {
        !self.folding.is_empty()
            && self
                .trees
                .get(tree)
                .and_then(|t| t.links.get(link))
                .filter(|l| matches!(l.parent, Parent::Link(_)))
                .and_then(|l| l.joint.as_ref())
                .is_some_and(|(j, _)| self.folding.contains_key(j))
    }

    /// Drops the step's contacts within each folding joint's radius; whether there were any.
    pub(super) fn fold_contacts(&mut self) -> bool {
        if self.folding.is_empty() {
            return false;
        }
        let mut contacts = core::mem::take(&mut self.contacts);
        let dropped = self.drop_folded(&mut contacts);
        self.contacts = contacts;
        dropped
    }

    /// Drops the points found within its radius of each folding joint between the two sides it joins; whether there were
    /// any.
    pub(super) fn drop_folded(&self, contacts: &mut kn_contact::ContactSet) -> bool {
        let weld = |b: usize| -> Weld {
            let w = self.welded_to(b);
            (w, if w.is_some() { usize::MAX } else { b })
        };
        let folds: Vec<(Weld, Weld, kn_math::DVec3, f64)> = self
            .folding
            .iter()
            .filter_map(|(&ji, &clear)| {
                let j = self.joints.get(ji)?;
                let at = self.pose_of(j.parent).transform_point(j.desc.anchor_parent);
                Some((weld(j.parent), weld(j.child), at, clear * clear))
            })
            .collect();
        contacts.sift(|a, b| {
            let (wa, wb) = (weld(a), weld(b));
            let (_, _, at, near) =
                folds.iter().find(|&&(p, c, ..)| (p == wa && c == wb) || (p == wb && c == wa)).copied()?;
            let pose = self.pose_of(a);
            Some(move |p: &kn_contact::ContactPoint| (pose.transform_point(p.local_a) - at).length_squared() > near)
        })
    }
}
