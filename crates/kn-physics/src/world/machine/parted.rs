//! A world with both solvers in one step: the machine solver has the machines that it takes, and the world's own has the rest.
//!
//! Nothing ties the two parts together, or they would be one machine ([`super::islands`]), so one part's step reads nothing that the
//! other's writes. Each is made with the other's trees sat out as sleepers are: neither solver steps, wakes or reads those. The machines go
//! first, then the rest ([`World::step_aside`]), and at the step's end the two are awake together again ([`World::take_in`]).
//!
//! What a contact, a limit or a coupling did is kept as an impulse over the last substep, of whichever length that was. The two parts may
//! have cut the step differently, so the machines' stand between steps as forces of the same size over the rest's length, and are brought back to
//! their own as the next step begins.

use kn_body::Place;

use super::{Built, World};
use crate::JointId;

/// The trees of the machines that have made a step while the rest makes it.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Aside {
    /// Those sat out; none between steps.
    trees: Vec<usize>,
    /// The length of the machines' last substep, s, and of the rest's which their impulses are kept over; none before the first such step.
    lengths: Option<(f64, f64)>,
    /// How many substeps the machines took.
    #[serde(default)]
    substeps: usize,
}

impl World {
    /// Steps the machines `built` while the rest sits out, then sits them out for the rest's step.
    /// `last` is what the step before left.
    pub(super) fn step_aside(&mut self, built: &mut Built, last: &Aside) -> Aside {
        let here = |world: &Self, on: bool| {
            let trees = world.trees.iter().zip(&built.seats.tree).enumerate();
            trees.filter(|(_, (t, at))| !t.asleep && at.is_some() == on).map(|(i, _)| i).collect::<Vec<_>>()
        };
        let (machines, rest) = (here(self, true), here(self, false));
        let was = (self.impulse_step, self.substeps_now, self.contact_scale);
        self.sit_out(&rest);
        if let Some((own, kept)) = last.lengths {
            self.stretch(own / kept);
            self.impulse_step = own;
        }
        self.machine_parts(built);
        let (h, substeps) = (self.impulse_step, self.substeps_now);
        (self.impulse_step, self.substeps_now, self.contact_scale) = was;
        self.rise(&rest);
        self.sit_out(&machines);
        Aside { trees: machines, lengths: Some((h, h)), substeps }
    }

    /// The machines and the rest awake together again as the step ends.
    pub(crate) fn take_in(&mut self) {
        let Some(mut machine) = self.machine.take() else { return };
        let trees = core::mem::take(&mut machine.aside.trees);
        self.rise(&trees);
        if let Some((own, kept)) = &mut machine.aside.lengths {
            *kept = self.impulse_step;
            // The rest's impulses stand as they are.
            let rest: Vec<usize> = (0..self.trees.len()).filter(|t| trees.binary_search(t).is_err()).collect();
            self.sitting = Some(self.mask(&rest));
            self.stretch(*kept / *own);
            self.sitting = None;
            if let Some(built) = &machine.built {
                self.take_efforts(built, *kept, |_| true);
            }
        }
        self.machine = Some(machine);
    }

    /// Whether the last step moved the joint by the rate that each part of it ended with, `x₁ = x₀ + h v₁`, and in how many parts;
    /// `None` where it went by the mean of its rates at the step's two ends, as a free motion does. The machine solver moves its
    /// joints so in every substep, and the world's own those of a tree that a compliant coupling drives. Who pushes a joint by what its
    /// motion stores asks this, to push at the middle of the step (`kn-couple`).
    #[must_use]
    pub fn moved_by_ends(&self, joint: JointId) -> Option<usize> {
        let kn_articulation::JointPlace::Tree { tree, .. } = self.joints.get(self.joint_at(joint))?.place else {
            return None;
        };
        let machine = self.machine.as_deref();
        if let Some(built) = machine.and_then(|m| m.built.as_ref())
            && built.seats.tree.get(tree).copied().flatten().is_some()
        {
            return Some(machine.filter(|m| !m.stepped).map_or(self.substeps_now, |m| m.aside.substeps));
        }
        self.by_ends.binary_search(&tree).ok().map(|_| self.substeps_now)
    }

    /// Every impulse, the machines' too, has been brought to a substep of `h`.
    pub(crate) fn keep_over(&mut self, h: f64) {
        if let Some((_, kept)) = self.machine.as_mut().and_then(|m| m.aside.lengths.as_mut()) {
            *kept = h;
        }
    }

    /// The impulses of what does not sit out as `by` times as long a substep would have had them.
    pub(super) fn stretch(&mut self, by: f64) {
        if by == 1.0 {
            return;
        }
        let out: Vec<bool> = self.contacts.pairs().iter().map(|p| self.sits(p.a) || self.sits(p.b)).collect();
        for ((_, run), _) in self.contacts.runs_mut().into_iter().zip(out).filter(|(_, out)| !out) {
            for p in run {
                p.lambda_n *= by;
                p.lambda_t = p.lambda_t.map(|t| t * by);
            }
        }
        let out: Vec<bool> = self.joints.iter().map(|j| self.sits(j.parent) || self.sits(j.child)).collect();
        for (j, _) in self.joints.iter_mut().zip(out).filter(|(_, out)| !out) {
            j.lambda.iter_mut().skip(3).for_each(|l| *l *= by);
        }
    }

    /// Which trees `among` holds.
    fn mask(&self, among: &[usize]) -> Vec<bool> {
        let mut mask = vec![false; self.trees.len()];
        for &t in among {
            if let Some(slot) = mask.get_mut(t) {
                *slot = true;
            }
        }
        mask
    }

    /// Sits the awake trees `who` out.
    pub(super) fn sit_out(&mut self, who: &[usize]) {
        self.sitting = Some(self.mask(who));
        who.iter().for_each(|&t| self.set_asleep(t, true));
    }

    /// Takes them in again.
    pub(super) fn rise(&mut self, who: &[usize]) {
        self.sitting = None;
        who.iter().for_each(|&t| self.set_asleep(t, false));
    }

    pub(super) fn set_asleep(&mut self, tree: usize, asleep: bool) {
        if let Some(t) = self.trees.get_mut(tree) {
            t.asleep = asleep;
        }
    }

    /// Whether body `b` is on a tree that sits this part of the step out.
    pub(crate) fn sits(&self, b: usize) -> bool {
        let Some(sitting) = &self.sitting else { return false };
        match self.bodies.get(b).map(|e| e.place) {
            Some(Place::Link { tree, .. }) => sitting.get(tree).copied().unwrap_or(false),
            _ => false,
        }
    }
}
