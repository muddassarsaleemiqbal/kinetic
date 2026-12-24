//! What a [`super::Locker`] asks of the machine whose joints it locks, and a [`World`]'s answers.

use kn_physics::{Effort, JointId, World};

/// A machine whose standing joints can be locked, whatever solver steps it.
pub trait Lockable {
    /// Its joints that can be locked, by what moves together: each alone, or with those it moves with through a closed
    /// loop or a gear.
    fn moving_together(&self) -> Vec<Vec<JointId>>;

    /// How fast a joint moves, its size, rad/s or m/s; `None` for a broken one.
    fn speed(&self, joint: JointId) -> Option<f64>;

    /// A joint's own friction, its brake in it; `None` for one that cannot be locked.
    fn friction(&self, joint: JointId) -> Option<Effort>;

    /// What a joint's drive gives at rest.
    fn drive(&self, joint: JointId) -> Option<Effort>;

    /// The force a joint bears, N: its size, and the size of what is across its axis.
    fn borne(&self, joint: JointId) -> (f64, f64);

    /// Whether a joint is locked.
    fn is_locked(&self, joint: JointId) -> bool;

    /// Locks a function's joints, all that move together, each with what holds it, if less than `share` of that is in
    /// use; whether it did.
    fn lock(&mut self, holds: &[(JointId, Effort)], share: f64) -> bool;

    /// Lets a joint go with all that are locked with it; whether it was locked.
    fn unlock(&mut self, joint: JointId) -> bool;
}

impl Lockable for World {
    fn moving_together(&self) -> Vec<Vec<JointId>> {
        Self::moving_together(self)
    }

    fn speed(&self, joint: JointId) -> Option<f64> {
        self.joint_speed(joint)
    }

    fn friction(&self, joint: JointId) -> Option<Effort> {
        self.joint_friction(joint)
    }

    fn drive(&self, joint: JointId) -> Option<Effort> {
        self.joint_drive(joint)
    }

    fn borne(&self, joint: JointId) -> (f64, f64) {
        self.joint_load(joint).map_or((0.0, 0.0), |l| {
            let mut across = l.force;
            across.x = 0.0;
            (l.force.length(), across.length())
        })
    }

    fn is_locked(&self, joint: JointId) -> bool {
        Self::is_locked(self, joint)
    }

    fn lock(&mut self, holds: &[(JointId, Effort)], share: f64) -> bool {
        // A joint alone without a drive is let go by the first it is given; anything else is held by its drives.
        if let [(joint, hold)] = holds
            && self.joint_drive(*joint).is_none_or(|d| super::size(d) <= 0.0)
        {
            return self.hold_share(*joint, *hold).is_some_and(|s| s < share) && self.lock_joint(*joint, *hold).is_ok();
        }
        self.hold_share_together(holds).is_some_and(|s| s < share) && self.lock_joints(holds).is_ok()
    }

    fn unlock(&mut self, joint: JointId) -> bool {
        self.unlock_joint(joint)
    }
}
