//! A sleeping tree's mass changed slowly: checked statically instead of woken (`docs/decisions.md` §37, §38).
//!
//! A mass set on a sleeping body (a bucket being filled or drained) changes its equilibrium, and a change could reach a
//! weld near its strength, tip what it rests on, or move the friction its supports need. Waking for every change kept
//! scene G's poured buckets, and every tree touching them, awake for the whole pour. A change slower than
//! [`QUIET_RATE`] of the body's mass a second leaves the tree asleep, measured since its last change; the first change
//! after the tree fell asleep is measured over one step (its rate before is not known), so it is quiet only up to
//! [`QUIET_RATE`] times the step. At each sleep cadence the trees the changes reach are checked statically with the new
//! loads (`statics.rs`): each rigid tree balanced on its contacts with the changes on it, top down, and it wakes if a
//! contact would have to pull (it tips), a pair nears its friction cone, a weld nears its strength, the path cannot be
//! followed, or a tree's load has moved more than [`CAP`] from where it slept. A faster or larger change wakes it at
//! once, as before. Changes of either sign are checked (a drained counterweight; round 21 review, findings 1 to 3).

mod statics;

use kn_body::Place;
use kn_math::DVec3;

use super::World;
use crate::MassProperties;

/// The quickest change of mass, as a share of the body's mass a second, that leaves a sleeping tree asleep; no change
/// larger than this share in one go does (the parent agent's decision under the owner's delegation, §37).
pub(super) const QUIET_RATE: f64 = 0.01;
/// A member joint whose utilisation, bounded under the new load, reaches this wakes its group: near its strength.
const WELD_NEAR: f64 = 0.9;
/// A loaded contact pair whose friction is this share of its cone or more wakes its group. The check adds the changes
/// to the impulses the solver left at sleep, which carry a little of the biased pass's push in the normal: a box on a
/// 28.6° slope, 0.91 of its cone by the statics, read 0.86 (§37), so in that case this is about 0.95 of the statics'
/// cone.
const FRICTION_NEAR: f64 = 0.9;
/// A sleeping tree whose load has changed since it fell asleep by more than this share of the load its supports then
/// carried (its weight and what rested on it), in the sum of the changes' magnitudes, wakes (the parent agent's
/// decision, §38). The check is linear about the state the solver left at sleep: the contact set, the points' places,
/// the deflections and the share of the load among redundant supports are taken as they were, and the change is laid
/// on them by the least-work distribution. Each of those departs from the truth by no more than in proportion to the
/// change, so bounding the change at 5 % of the load keeps what the check can miss within 5 % of the load, half the
/// margins the check wakes at ([`WELD_NEAR`], [`FRICTION_NEAR`]: 10 %).
const CAP: f64 = 0.05;

/// A link's mass changed while its tree sleeps.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Reload {
    tree: usize,
    link: usize,
    /// The link's mass when its tree fell asleep, which its loads then were found with, kg.
    slept: f64,
    /// The step of its last change.
    at: u64,
}

impl Reload {
    /// The tree changed.
    pub(super) const fn tree(&self) -> usize {
        self.tree
    }

    /// The same change, its tree's index moved on by `trees` (a world joined into another, `absorb.rs`).
    pub(super) const fn shifted(self, trees: usize) -> Self {
        Self { tree: self.tree + trees, ..self }
    }
}

impl Reload {
    /// Its change's step moved as `moved` says ([`World::recount`]).
    pub(super) fn recount(&mut self, moved: impl Fn(u64) -> u64) {
        self.at = moved(self.at);
    }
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

    /// The static check of every sleeping tree whose mass changed quietly (above, `statics.rs`); wakes, from outside,
    /// each tree changed if any tree the changes reach does not hold.
    pub(super) fn check_reloads(&mut self) {
        self.reload_due = None;
        self.forget_reloads();
        if self.reloads.is_empty() || self.group_holds() {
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
}

#[cfg(test)]
mod tests;
