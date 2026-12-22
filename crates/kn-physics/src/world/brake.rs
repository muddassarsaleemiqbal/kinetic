//! A joint's dry friction changed as it runs: a brake put on its shaft or let off it, a clamp on its slide.

use kn_articulation::{JointFriction, JointKind, JointPlace};

use super::{JointId, World};

impl World {
    /// Sets the dry friction a joint moves against from the next step on, in place of the one it was made with
    /// ([`crate::JointDesc::with_friction`]): what a parking brake grips with, and nothing once it is let off. A joint
    /// locked ([`World::lock_joint`]) under more than this is let go, with those locked with it; one whose friction
    /// changes is woken. Returns `false`, changing nothing, for a joint not in this world or a friction that is
    /// negative or not finite; the refusal is counted ([`World::refused`]).
    pub fn set_joint_friction(&mut self, joint: JointId, friction: JointFriction) -> bool {
        let ji = self.joint_at(joint);
        let ok = |x: f64| x.is_finite() && x >= 0.0;
        let own = self.locks.get(&ji).map(|l| l.friction()).or(self.joints.get(ji).map(|j| j.desc.friction));
        let (Some(own), true) = (own, ok(friction.torque.value()) && ok(friction.force.value())) else {
            self.refused += 1;
            return false;
        };
        if own == friction {
            return true;
        }
        if friction.torque.value() < own.torque.value() || friction.force.value() < own.force.value() {
            self.unlock_joint(joint);
        }
        if let Some(lock) = self.locks.get_mut(&ji) {
            lock.set_friction(friction);
        } else if let Some(j) = self.joints.get_mut(ji) {
            j.desc.friction = friction;
            // A loop joint's kept impulses past its rows across its axis are its friction's (`turning.rs`); a pin that
            // turns freely has no row to write them again.
            if j.place == JointPlace::Loop && friction.torque.value() == 0.0 {
                let first = match j.desc.kind {
                    JointKind::Fixed => 6,
                    JointKind::Hinge { .. } | JointKind::Pin { .. } => 5,
                    _ => 3,
                };
                j.lambda.iter_mut().skip(first).for_each(|l| *l = 0.0);
            }
        }
        self.edits += 1;
        self.wake_joint(ji);
        true
    }
}
