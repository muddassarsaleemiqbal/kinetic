//! A pin's friction that follows its load (§617's Left): a plain pin of radius `r` pressed with `N` across its axis takes
//! `μ r N` to turn, so a loaded boom's pins rub and an idle one's hardly do ([`World::set_joint_bearing`]).
//!
//! **A step late.** The breakaway torque of a step is of the load the joint carried in the last one ([`World::joint_load`]). What
//! the friction gives back to that load is its torque over the member's length, a hundredth of it, so nothing builds up from step
//! to step. It is written past the world's edits: nothing is woken or planned again for it.

use kn_articulation::{JointFriction, JointKind, JointPlace};
use kn_structure::JointLoad;
use kn_units::{Meters, NewtonMeters};

use super::{JointId, World};

/// A plain bearing: a pin in its bush, or a ball in its socket.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlainBearing {
    /// The radius it rubs at.
    pub radius: Meters,
    /// Its coefficient of friction.
    pub friction: f64,
}

/// A joint's bearing, and the friction it has besides: seals, preload, a brake.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Rubbing {
    bearing: PlainBearing,
    own: JointFriction,
}

impl Rubbing {
    /// The breakaway friction under `load`: a pin's by the force across its axis, a ball's by the whole force. A pin's thrust rubs
    /// its washers at the pin's own radius.
    fn under(&self, kind: JointKind, load: &JointLoad) -> JointFriction {
        let f = load.force;
        let pressed = match kind {
            JointKind::Ball | JointKind::Socket { .. } => f.length(),
            _ => kn_math::det::hypot(f.y, f.z) + f.x.abs(),
        };
        let torque = self.bearing.friction * self.bearing.radius.value() * pressed;
        JointFriction { torque: NewtonMeters::new(self.own.torque.value() + torque), ..self.own }
    }
}

impl World {
    /// Gives a hinge or a ball a plain bearing, whose friction follows the load it carries, on top of the dry friction it has
    /// ([`crate::JointDesc::with_friction`], [`World::set_joint_friction`]); `None` takes it away. Returns `false`, changing nothing, for a joint
    /// that is not in this world, is broken or is neither, and for a radius or coefficient that is negative or not finite; the refusal is
    /// counted ([`World::refused`]).
    pub fn set_joint_bearing(&mut self, joint: JointId, bearing: Option<PlainBearing>) -> bool {
        let ji = self.joint_at(joint);
        let own = self.own_friction(ji);
        let ok = |x: f64| x.is_finite() && x >= 0.0;
        let sound = bearing.is_none_or(|b| ok(b.radius.value()) && ok(b.friction));
        let (Some(own), true) = (own.filter(|_| self.rubs(ji)), sound) else {
            self.refused += 1;
            return false;
        };
        match bearing {
            Some(bearing) => {
                self.bearings.insert(ji, Rubbing { bearing, own });
                self.rub(ji);
            }
            None => {
                self.bearings.remove(&ji);
                self.write_friction(ji, own);
            }
        }
        true
    }

    /// The plain bearing `joint` turns in, if it was given one.
    #[must_use]
    pub fn joint_bearing(&self, joint: JointId) -> Option<PlainBearing> {
        self.bearings.get(&self.joint_at(joint)).map(|r| r.bearing)
    }

    /// Whether joint `ji` turns on a pin or a ball, locked or not.
    fn rubs(&self, ji: usize) -> bool {
        self.turning_kind(ji).is_some()
    }

    fn turning_kind(&self, ji: usize) -> Option<JointKind> {
        let j = self.joints.get(ji).filter(|j| j.place != JointPlace::Broken)?;
        let kind = self.locks.get(&ji).map_or(j.desc.kind, super::lock::Lock::kind);
        let turns = matches!(
            kind,
            JointKind::Hinge { .. } | JointKind::Pin { .. } | JointKind::Ball | JointKind::Socket { .. }
        );
        turns.then_some(kind)
    }

    /// The dry friction joint `ji` has besides its bearing's.
    pub(super) fn own_friction(&self, ji: usize) -> Option<JointFriction> {
        let now = || self.locks.get(&ji).map(|l| l.friction()).or(self.joints.get(ji).map(|j| j.desc.friction));
        self.bearings.get(&ji).map(|r| r.own).or_else(now)
    }

    /// Writes joint `ji`'s dry friction, the whole of it, locked or not.
    pub(super) fn write_friction(&mut self, ji: usize, friction: JointFriction) {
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
    }

    /// Sets joint `ji`'s own friction, and what it has in all by its bearing.
    pub(super) fn set_own_friction(&mut self, ji: usize, friction: JointFriction) {
        if let Some(r) = self.bearings.get_mut(&ji) {
            r.own = friction;
            self.rub(ji);
        } else {
            self.write_friction(ji, friction);
        }
    }

    /// Gives joint `ji` the friction of its bearing under the load it carries.
    fn rub(&mut self, ji: usize) {
        let (Some(kind), Some(r)) = (self.turning_kind(ji), self.bearings.get(&ji)) else { return };
        let Some(j) = self.joints.get(ji) else { return };
        let friction = r.under(kind, &j.load);
        self.write_friction(ji, friction);
    }

    /// At a step's end, its loads read: every bearing's friction for the next.
    pub(super) fn rub_bearings(&mut self) {
        if self.bearings.is_empty() {
            return;
        }
        let all: Vec<usize> = self.bearings.keys().copied().collect();
        for ji in all {
            self.rub(ji);
        }
    }
}
