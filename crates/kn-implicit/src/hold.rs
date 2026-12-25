//! What holds a joint still along its free motion, and what it bears: a brake put on it or let off, and what a caller
//! that locks standing joints has to know first.

use kn_math::DVec3;

use crate::model::Kind;
use crate::rows::Joint;
use crate::solver::{Owner, ReactionLoad, Solver};

impl Solver {
    fn joint(&self, joint: usize) -> Option<&Joint> {
        self.joint_of.get(joint).copied().flatten().and_then(|j| self.joints.get(j))
    }

    /// Joint `joint`'s dry friction along its free motion, N or N m; `None` for a weld or a ball.
    #[must_use]
    pub fn joint_friction(&self, joint: usize) -> Option<f64> {
        self.joint(joint).filter(|j| matches!(j.kind, Kind::Hinge | Kind::Slider)).map(|j| j.friction)
    }

    /// Gives joint `joint` the dry friction `friction` (N or N m) from the next step on: a brake put on or let off.
    /// More than it had takes hold of the joint where it stands, and slides if the next step asks more of it.
    pub fn set_joint_friction(&mut self, joint: usize, friction: f64) {
        let Some(j) = self.joint_of.get(joint).copied().flatten().and_then(|j| self.joints.get_mut(j)) else { return };
        if friction > j.friction && (j.fric != 0 || j.friction <= 0.0) {
            (j.fric, j.q_hold) = (0, j.q);
        }
        j.friction = friction.max(0.0);
    }

    /// What joint `joint` put on its second body over the last step, world, all six of it, and where (on its first the
    /// opposite); read only where they are tracked ([`Solver::set_track_reactions`]). A coupling's effort is not in it.
    #[must_use]
    pub fn joint_reaction(&self, joint: usize) -> Option<ReactionLoad> {
        let j = self.joint(joint)?;
        Some(ReactionLoad { at: j.reaction_at, force: j.reaction_force, moment: j.reaction_moment })
    }

    /// Coupling `coupling`'s effort over the last step: what it put on each of its joints is that times its ratio there.
    #[must_use]
    pub fn coupling_effort(&self, coupling: usize) -> f64 {
        let first = self.pattern.dims.len() - self.rows.len();
        let group = self.rows.iter().position(|(_, o)| matches!(o, Owner::Coupling(c) if *c == coupling));
        let row = group.and_then(|k| self.pattern.offset.get(first + k));
        row.and_then(|&r| self.scratch.x.get(r)).map_or(0.0, |x| -x / self.settings.step)
    }

    /// The effort joint `joint`'s drive gives at rest ([`Solver::set_drive`]), N or N m.
    #[must_use]
    pub fn joint_drive(&self, joint: usize) -> f64 {
        self.joint(joint).map_or(0.0, |j| j.drive)
    }

    /// The effort joint `joint`'s dry friction gave over the last step, its size, N or N m: all it has while it
    /// slides, what was asked of it while it sticks, none while the joint stands on a stop.
    #[must_use]
    pub fn friction_borne(&self, joint: usize) -> f64 {
        let Some(j) = self.joint(joint).filter(|j| j.freed && j.friction > 0.0 && j.limit == 0) else { return 0.0 };
        if j.fric != 0 {
            return j.friction;
        }
        let first = self.pattern.dims.len() - self.rows.len();
        let row = self.pattern.offset.get(first + j.group).map(|o| o + j.rows() - 1);
        row.and_then(|r| self.scratch.x.get(r)).map_or(0.0, |x| x.abs() / self.settings.step)
    }

    /// The force joint `joint`'s anchor put on its second body over the last step, world, N: a slider's is across its
    /// axis alone.
    #[must_use]
    pub fn joint_force(&self, joint: usize) -> DVec3 {
        self.joint(joint).map_or(DVec3::ZERO, |j| j.force)
    }
}

#[cfg(test)]
mod tests;
