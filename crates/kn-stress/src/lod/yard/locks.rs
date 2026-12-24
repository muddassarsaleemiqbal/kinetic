//! A crane's joints locked and let go while the machine solver steps it (`kn-implicit`): what stands still is held where
//! it stands by dry friction of as much as holds it, its parking brake, its cylinders' trapped oil and its pins' own
//! ([`Locker`](kn_lod_mech::Locker) says how much). Its oil goes on pushing, so the lock bears only what changes, and
//! slides past its hold as a brake does; what slides is let go.

use kn_lod_mech::{LOCK_BELOW, Lockable};
use kn_physics::{Effort, JointId, World};
use kn_units::{NewtonMeters, Newtons};

use crate::implicit::scene::ImplicitIsland;

/// What moves together on a crane, and what of it is locked.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Locks {
    /// Each function's joints, with the friction each had before it was locked while it is.
    functions: Vec<(Vec<JointId>, Option<Vec<f64>>)>,
}

/// A crane with its locks: what the locker looks at.
pub(super) struct Standing<'a> {
    pub(super) island: &'a mut ImplicitIsland,
    pub(super) locks: &'a mut Locks,
}

impl Locks {
    /// None locked yet of what moves together in `world`.
    pub(super) fn new(world: &World) -> Self {
        Self { functions: world.moving_together().into_iter().map(|joints| (joints, None)).collect() }
    }

    /// How many joints are locked.
    pub(super) fn locked(&self) -> usize {
        self.functions.iter().filter(|f| f.1.is_some()).map(|f| f.0.len()).sum()
    }

    fn of(&self, joint: JointId) -> Option<usize> {
        self.functions.iter().position(|f| f.0.contains(&joint))
    }
}

impl Standing<'_> {
    /// Lets go every function that slid under more than its hold over the last step.
    pub(super) fn let_go(&mut self) {
        for n in 0..self.locks.functions.len() {
            let Some((joints, Some(_))) = self.locks.functions.get(n) else { continue };
            if joints.iter().any(|&j| self.speed(j).is_some_and(|v| v >= LOCK_BELOW)) {
                self.free(n);
            }
        }
    }

    /// Puts a brake of `torque` on a joint, or lets it off: what it holds with is new, so a lock on it is let go.
    pub(super) fn brake(&mut self, joint: JointId, torque: NewtonMeters) {
        let _ = self.unlock(joint);
        if let Some((k, _)) = self.island.joint(joint) {
            self.island.solver_mut().set_joint_friction(k, torque.value());
        }
    }

    /// Lets function `n` go; whether it was locked.
    fn free(&mut self, n: usize) -> bool {
        let Some((joints, was)) = self.locks.functions.get_mut(n) else { return false };
        let Some(was) = was.take() else { return false };
        for (&joint, friction) in joints.iter().zip(was) {
            if let Some((k, _)) = self.island.joint(joint) {
                self.island.solver_mut().set_joint_friction(k, friction);
            }
        }
        true
    }
}

impl Lockable for Standing<'_> {
    fn moving_together(&self) -> Vec<Vec<JointId>> {
        self.locks.functions.iter().map(|f| f.0.clone()).collect()
    }

    fn speed(&self, joint: JointId) -> Option<f64> {
        let (k, _) = self.island.joint(joint)?;
        Some(self.island.solver().joint_motion(k).1.abs())
    }

    fn friction(&self, joint: JointId) -> Option<Effort> {
        let (k, turns) = self.island.joint(joint)?;
        self.island.solver().joint_friction(k).map(|f| effort(f, turns))
    }

    fn drive(&self, joint: JointId) -> Option<Effort> {
        let (k, turns) = self.island.joint(joint)?;
        Some(effort(self.island.solver().joint_drive(k), turns))
    }

    fn borne(&self, joint: JointId) -> (f64, f64) {
        let force = self.island.joint(joint).map_or(0.0, |(k, _)| self.island.solver().joint_force(k).length());
        (force, force)
    }

    fn is_locked(&self, joint: JointId) -> bool {
        self.locks.of(joint).and_then(|n| self.locks.functions.get(n)).is_some_and(|f| f.1.is_some())
    }

    fn lock(&mut self, holds: &[(JointId, Effort)], share: f64) -> bool {
        let Some(n) = holds.first().and_then(|h| self.locks.of(h.0)) else { return false };
        let mut was = Vec::with_capacity(holds.len());
        for &(joint, hold) in holds {
            let Some((k, _)) = self.island.joint(joint) else { return false };
            let solver = self.island.solver();
            // Standing still, a joint without friction is in balance: only what its brake bears is asked of its lock.
            if solver.friction_borne(k) > share * size(hold) {
                return false;
            }
            was.push(solver.joint_friction(k).unwrap_or(0.0));
        }
        for &(joint, hold) in holds {
            if let Some((k, _)) = self.island.joint(joint) {
                self.island.solver_mut().set_joint_friction(k, size(hold));
            }
        }
        if let Some(f) = self.locks.functions.get_mut(n) {
            f.1 = Some(was);
        }
        true
    }

    fn unlock(&mut self, joint: JointId) -> bool {
        self.locks.of(joint).is_some_and(|n| self.free(n))
    }
}

/// `value` as the effort of a joint that `turns` or slides.
const fn effort(value: f64, turns: bool) -> Effort {
    if turns { Effort::Torque(NewtonMeters::new(value)) } else { Effort::Force(Newtons::new(value)) }
}

/// An effort's size, N m or N.
const fn size(effort: Effort) -> f64 {
    match effort {
        Effort::Torque(t) => t.value().abs(),
        Effort::Force(f) => f.value().abs(),
    }
}
