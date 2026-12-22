//! Joints locked together: a machine's function whose joints move as one, the boom's pivot with its lift cylinder's
//! pins and rod and the loop they close, or a drum with its geared motor (`docs/design/lod-mechanical.md` §4.1, rule 3,
//! and §5.1, rule 1).
//!
//! **What moves together.** A loop joint ties every joint on its path through the tree, a ratio coupling its terms; a
//! joint reached by either brings its own ([`World::moves_with`]). Locked, they are all welds: the loop's two sides are
//! one rigid part, so it has no rows (`kn-constraint`, `Scene::rigidly_joined`), and the coupling has no term that
//! moves.
//!
//! **What holds them, by virtual work.** The joints' small motions `δq` that the loops and couplings allow are the null
//! space of their Jacobian, `J δq = 0` (`motions.rs`): one for a boom on its cylinder, more for a wheel's linkage on its
//! balls. The welds of a locked loop share its load any way they like, but the work of the loads they carry over a
//! motion `r` the loop allows does not depend on it: the loop's own forces do none (Lanczos, *The Variational Principles
//! of Mechanics*, 4th ed., 1970, chapter 3). So what must hold the function still against `r` is `Σ rᵢ · (τᵢ − dᵢ)`, `τᵢ`
//! the load weld `i` carries along its joint's freedom and `dᵢ` its drive, and what may is `Σ |rᵢ| hᵢ`, each joint's own
//! hold; past [`super::GIVES`] of it on any of the motions all are let go together.
//!
//! **A function's drives go on driving it.** A held cylinder pushes with its trapped oil's pressure; its circuit gives
//! that line anew each step (`kn-couple`), and here a new line is what holds the function, not a reason to let it go: a
//! valve that opens raises the pressure, the balance is lost, and the function is free for the next step.

use kn_articulation::{Effort, ExternalSide, JointPlace};
use kn_math::DVec3;

use super::{Lock, LockError};
use crate::world::{JointId, World};

impl World {
    /// Locks a function's joints together where they stand, each with what holds it still beside its drive and spring
    /// (its friction, a brake, the change of load its cylinder's trapped oil takes up): `joints` is everything that
    /// moves together ([`World::moves_with`]). A new drive on one of them holds it from then on rather than letting it
    /// go; all are let go together when what is left over asks more than 95 % of their holds, taken over a motion they
    /// can make together (module documentation), or by [`World::unlock_joint`] on any of them.
    ///
    /// # Errors
    ///
    /// [`LockError`], every joint left as it was: `Shared` where `joints` leaves out one that moves with them or an
    /// external row is on one of them.
    pub fn lock_joints(&mut self, joints: &[(JointId, Effort)]) -> Result<(), LockError> {
        let mut holds: Vec<(usize, f64)> = Vec::new();
        for &(joint, hold) in joints {
            let j = self.joint_at(joint);
            if self.locks.contains_key(&j) || holds.iter().any(|h| h.0 == j) {
                return Err(LockError::Locked);
            }
            holds.push((j, self.hold_of(j, hold)?));
        }
        holds.sort_unstable_by_key(|h| h.0);
        let set: Vec<usize> = holds.iter().map(|h| h.0).collect();
        let Some(&top) = set.first() else { return Err(LockError::NotLockable) };
        let taken = |j: usize| set.binary_search(&j).is_ok();
        let whole =
            self.functions().iter().filter(|f| f.iter().any(|&j| taken(j))).all(|f| f.iter().all(|&j| taken(j)));
        let rowed = |s: &ExternalSide| matches!(s, ExternalSide::Dof { joint, .. } if taken(*joint));
        if !whole || self.externals.iter().any(|e| e.sides.iter().flatten().any(rowed)) {
            return Err(LockError::Shared);
        }
        // On links a body, as `World::lock_joint` finds them.
        self.edits += 1;
        self.lone.resident = false;
        for child in set.iter().filter_map(|&j| self.joints.get(j).map(|e| e.child)).collect::<Vec<_>>() {
            self.explode_of(child);
        }
        let moves = self.motions_of(&set).ok_or(LockError::NotLockable)?;
        for (&(j, hold), parts) in holds.iter().zip(moves) {
            self.weld_here(j, hold, Some((top, parts)))?;
        }
        // What the loops and couplings carried they carry no longer, nor hold through the next free motion.
        for l in 0..self.joints.len() {
            let closes = self.joints.get(l).is_some_and(|e| {
                e.place == JointPlace::Loop && e.lambda_step != 0.0 && self.loop_path(e).iter().any(|&j| taken(j))
            });
            if closes && let Some(e) = self.joints.get_mut(l) {
                (e.lambda, e.before, e.lambda_step) = ([0.0; 6], [0.0; 6], 0.0);
            }
        }
        for c in self.couplings.iter_mut().filter(|c| c.terms.iter().any(|t| taken(t.0))) {
            c.lambda = 0.0;
            if let Some(k) = c.compliant.as_deref_mut() {
                k.lambda.fill(0.0);
            }
        }
        Ok(())
    }

    /// The joints locked with `ji`, itself among them.
    pub(super) fn locked_with(&self, ji: usize) -> Vec<usize> {
        match self.locks.get(&ji).map(Lock::top) {
            Some(Some(top)) => self.locks.iter().filter(|(_, l)| l.top() == Some(top)).map(|(&j, _)| j).collect(),
            Some(None) => vec![ji],
            None => Vec::new(),
        }
    }

    /// The share of its joints' holds a locked function uses (module documentation).
    pub(super) fn function_share(&self, joints: &[usize]) -> f64 {
        let each = joints.iter().filter_map(|j| {
            let (lock, e) = (self.locks.get(j)?, self.joints.get(*j)?);
            Some(Held { lock, parts: &lock.with.as_ref()?.1, needed: lock.needed_along(&e.load, e.drive) })
        });
        share_together(&each.collect::<Vec<_>>())
    }

    /// The share of `joints`' holds that kept them still over the last step, locked together or not
    /// ([`World::lock_joints`]; [`World::hold_share`] for one joint): the work left over by their drives and springs in
    /// a motion they can make together, over the most their holds can do in it, the largest over their motions. `None`
    /// where [`World::lock_joints`] would refuse one of them for its kind.
    #[must_use]
    pub fn hold_share_together(&self, joints: &[(JointId, Effort)]) -> Option<f64> {
        let mut holds: Vec<(usize, Lock)> = Vec::with_capacity(joints.len());
        for &(joint, hold) in joints {
            let j = self.joint_at(joint);
            holds.push((j, self.as_locked(joint, self.hold_of(j, hold).ok()?)?));
        }
        holds.sort_unstable_by_key(|h| h.0);
        let set: Vec<usize> = holds.iter().map(|h| h.0).collect();
        if set.first().is_some_and(|j| self.locks.contains_key(j)) {
            return Some(self.function_share(&set));
        }
        let moves = self.motions_of(&set)?;
        let each = holds.iter().zip(&moves).filter_map(|((j, lock), parts)| {
            let e = self.joints.get(*j)?;
            Some(Held { lock, parts, needed: lock.needed_along(&e.load, e.drive) })
        });
        Some(share_together(&each.collect::<Vec<_>>()))
    }

    /// The effort a joint's drive gives at rest ([`World::set_joint_drive`]): a hinge's torque or a slider's force;
    /// `None` for any other joint, and one closing a loop or broken.
    #[must_use]
    pub fn joint_drive(&self, joint: JointId) -> Option<Effort> {
        let lock = self.as_locked(joint, 0.0)?;
        lock.effort(self.joints.get(self.joint_at(joint))?.drive)
    }
}

/// A function's joint: its lock, its part of each of the function's motions, and the effort that must hold it, along or
/// about its frame's axes.
struct Held<'a> {
    lock: &'a Lock,
    parts: &'a [DVec3],
    needed: DVec3,
}

/// The largest share, over a function's motions, of its joints' holds that `each` uses.
fn share_together(each: &[Held<'_>]) -> f64 {
    let motions = each.iter().map(|h| h.parts.len()).max().unwrap_or(0);
    (0..motions).map(|m| share_of(each, m)).fold(0.0, kn_math::det::max)
}

/// The share used against motion `m`.
fn share_of(each: &[Held<'_>], m: usize) -> f64 {
    let part = |h: &Held<'_>| h.parts.get(m).copied().unwrap_or(DVec3::ZERO);
    let needed: f64 = each.iter().map(|h| part(h).dot(h.needed)).sum();
    let hold: f64 = each.iter().map(|h| part(h).length() * h.lock.hold).sum();
    // A stop that one of them stands on holds the function against any effort towards it.
    let stopped = each.iter().any(|h| {
        let (low, high) = h.lock.on_stop();
        let along = part(h).x * needed;
        (along > 0.0 && low) || (along < 0.0 && high)
    });
    if needed == 0.0 || stopped {
        0.0
    } else if hold > 0.0 {
        needed.abs() / hold
    } else {
        f64::INFINITY
    }
}
