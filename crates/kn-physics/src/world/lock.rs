//! Locked joints: a joint nothing moves made rigid, its two bodies one rigid part, until its load says otherwise
//! (`docs/design/lod-mechanical.md` §4.1; Redon, Galoppo and Lin, "Adaptive dynamics of articulated bodies", *ACM
//! Transactions on Graphics* 24(3), 2005).
//!
//! A cab door, a stowed outrigger, a boom section on its holding valve: most of a machine's joints stand still at any
//! moment, held by friction, a brake, a closed valve or a stop, and each costs its links in every pass. Locked, the
//! joint is a weld in the pose it stands in, and the links it joins merge into one composite as welded links do
//! (`composite.rs`), exactly: mass, centre and inertia by the parallel-axis theorem.
//!
//! **Locking is an inelastic impact through the joint's own axis.** Whatever rate the joint still has (the caller
//! locks one that has stood still) is taken out by equal and opposite impulses on its two sides, the tree taking the
//! motion closest to its links' momenta (`Tree::take_momenta`): a free tree's linear and angular momentum stay as
//! they were, and its energy can only fall, by what the joint's rate held. Unlocked, the joint stands where it was
//! locked with no rate, so its bodies go on as the rigid part they were: nothing jumps.
//!
//! **What held it still holds it.** The effort needed to keep the joint still is read each step from the load the weld
//! carries (`welded.rs`): its part along the joint's freedom, less the joint's own drive and spring, which act as
//! they did. Past [`GIVES`] of what was said to hold it, the joint is unlocked as the next step starts, before it
//! would have slipped; a stop it stands on holds it against any effort towards the stop. A joint given a new drive is
//! unlocked at once. A blow past the hold finds the joint locked for the one step it starts in, and what it would have
//! moved the joint in that step (4 ms) is lost: a machine about to be struck is at full detail before it is
//! (`docs/design/lod.md` §3.1, contact proximity), its joints free.

use std::collections::BTreeMap;

use kn_articulation::{Drive, Effort, ExternalSide, JointDesc, JointKind, JointPlace, JointPos};
use kn_body::{Pose, Sv};
use kn_math::DVec3;
use kn_structure::JointLoad;

use super::{JointId, World};

mod motions;
mod together;

/// The share of its hold at which a locked joint is let go (`docs/design/lod-mechanical.md` §4.1): before the hold is
/// spent, so that the joint's own friction or brake takes the load over still standing.
const GIVES: f64 = 0.95;
/// How far off its stop a joint still stands on it, in radians or metres: well inside the depth a loaded stop's soft
/// row gives.
const ON_STOP: f64 = 1e-6;

/// Why a joint could not be locked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LockError {
    /// Not a hinge, slider or ball inside a tree: a weld, a bushing, a joint closing a loop, one that is broken or not
    /// in this world.
    NotLockable,
    /// Locked already.
    Locked,
    /// Another part of the machine moves with it: it lies on a closed loop's path, or it is a term of a coupling
    /// ([`World::lock_joints`] locks those together), or of an external row.
    Shared,
    /// The hold is not a finite effort of at least zero, or not of the joint's kind (a torque for a hinge or ball, a
    /// force for a slider).
    BadHold,
}

/// A locked joint: how it was before.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Lock {
    /// Its description, unlocked.
    desc: JointDesc,
    /// Where it stands.
    q: JointPos,
    /// What holds it still, N·m or N, either way.
    hold: f64,
    /// Locked in a function ([`World::lock_joints`]): its first joint's index, and this joint's part of each of its
    /// motions, along or about the joint's axes.
    with: Option<(usize, Vec<DVec3>)>,
}

/// The locked joints, by joint index.
pub(crate) type Locks = BTreeMap<usize, Lock>;

impl Lock {
    /// The effort something must give, along or about the joint's x axis, to keep it still under `load` with its
    /// drive at `drive` (a ball's: the size of the moment).
    fn needed(&self, load: &JointLoad, drive: f64) -> f64 {
        let spring = self.desc.compliance;
        match self.q {
            JointPos::Angle(q) => load.moment.x - drive + spring.angular_stiffness.value() * q,
            JointPos::Travel(q) => load.force.x - drive + spring.linear_stiffness.value() * q,
            JointPos::Rot(q) => (load.moment + kn_math::rotation_vector(q) * spring.angular_stiffness.value()).length(),
            JointPos::None | JointPos::Bushing { .. } => 0.0,
        }
    }

    /// The share of its hold `needed` uses: none where the stop it stands on pushes that way, and without end for a
    /// joint nothing holds.
    fn share(&self, needed: f64) -> f64 {
        let (low, high) = self.on_stop();
        if needed == 0.0 || (needed > 0.0 && low) || (needed < 0.0 && high) {
            0.0
        } else if self.hold > 0.0 {
            needed.abs() / self.hold
        } else {
            f64::INFINITY
        }
    }

    /// Its joint's own dry friction.
    pub(super) const fn friction(&self) -> kn_articulation::JointFriction {
        self.desc.friction
    }

    /// Changes it.
    pub(super) const fn set_friction(&mut self, friction: kn_articulation::JointFriction) {
        self.desc.friction = friction;
    }

    /// The first joint of the function it is locked in, if it is locked in one.
    fn top(&self) -> Option<usize> {
        self.with.as_ref().map(|w| w.0)
    }

    /// [`Lock::needed`] along or about each of the joint's axes.
    fn needed_along(&self, load: &JointLoad, drive: f64) -> DVec3 {
        match self.q {
            JointPos::Rot(q) => {
                load.moment + kn_math::rotation_vector(q) * self.desc.compliance.angular_stiffness.value()
            }
            _ => DVec3::X * self.needed(load, drive),
        }
    }

    /// Whether it stands on its lower stop, and on its upper one.
    fn on_stop(&self) -> (bool, bool) {
        match (self.desc.kind, self.q) {
            (JointKind::Hinge { limits: Some([lo, hi]) }, JointPos::Angle(q)) => {
                (q <= lo.value() + ON_STOP, q >= hi.value() - ON_STOP)
            }
            (JointKind::Slider { limits: Some([lo, hi]) }, JointPos::Travel(q)) => {
                (q <= lo.value() + ON_STOP, q >= hi.value() - ON_STOP)
            }
            _ => (false, false),
        }
    }

    /// The same lock renumbered, its world's joints taken after `joints` others.
    pub(crate) fn after(self, joints: usize) -> Self {
        Self { with: self.with.map(|(top, parts)| (top + joints, parts)), ..self }
    }

    /// `value` as the effort of its kind of joint.
    fn effort(&self, value: f64) -> Option<Effort> {
        match self.q {
            JointPos::Angle(_) | JointPos::Rot(_) => Some(Effort::Torque(kn_units::NewtonMeters::new(value))),
            JointPos::Travel(_) => Some(Effort::Force(kn_units::Newtons::new(value))),
            JointPos::None | JointPos::Bushing { .. } => None,
        }
    }

    /// The kind of joint it is, unlocked.
    pub(crate) fn kind(&self) -> JointKind {
        self.desc.kind
    }

    /// Its motion as [`World::joint_motion`] gives it: where it stands, still.
    pub(crate) fn position(&self) -> JointPos {
        self.q
    }
}

impl World {
    /// Locks a hinge, slider or ball where it stands: its two bodies move as one rigid part until
    /// [`World::unlock_joint`], a new drive on it, or a load that asks more than 95 % of `hold` along its freedom,
    /// which unlocks it as the next step starts. `hold` is what keeps it still either way beside its own drive and
    /// spring: its friction's breakaway, a brake, a closed valve's; a stop it stands on holds it besides. The caller
    /// locks a joint that stands still: any rate it has left is taken out as an inelastic impact, which keeps the
    /// machine's momentum (module documentation).
    ///
    /// # Errors
    ///
    /// [`LockError`]; the joint is left as it was.
    pub fn lock_joint(&mut self, joint: JointId, hold: Effort) -> Result<(), LockError> {
        let ji = self.joint_at(joint);
        if self.locks.contains_key(&ji) {
            return Err(LockError::Locked);
        }
        let hold = self.hold_of(ji, hold)?;
        if self.moves_with_others(ji) {
            return Err(LockError::Shared);
        }
        // On links a body: the composites either side of it split, its place its own link's.
        self.edits += 1;
        self.lone.resident = false;
        let Some(child) = self.joints.get(ji).map(|j| j.child) else { return Err(LockError::NotLockable) };
        self.explode_of(child);
        self.weld_here(ji, hold, None)
    }

    /// What `hold` holds joint `ji` with, N·m or N, if it is a joint that can be locked and a hold of its kind.
    fn hold_of(&self, ji: usize, hold: Effort) -> Result<f64, LockError> {
        let entry = self.joints.get(ji).ok_or(LockError::NotLockable)?;
        let hold = match (hold, entry.desc.kind) {
            (Effort::Torque(t), JointKind::Hinge { .. } | JointKind::Ball) => t.value(),
            (Effort::Force(f), JointKind::Slider { .. }) => f.value(),
            (_, JointKind::Fixed | JointKind::Bushing(_)) => return Err(LockError::NotLockable),
            _ => return Err(LockError::BadHold),
        };
        if !matches!(entry.place, JointPlace::Tree { .. }) {
            return Err(LockError::NotLockable);
        }
        if !hold.is_finite() || hold < 0.0 {
            return Err(LockError::BadHold);
        }
        Ok(hold)
    }

    /// Makes joint `ji`, on links a body, a weld where it stands, its tree taking the motion closest to its momenta.
    fn weld_here(&mut self, ji: usize, hold: f64, with: Option<(usize, Vec<DVec3>)>) -> Result<(), LockError> {
        let entry = self.joints.get(ji).ok_or(LockError::NotLockable)?;
        let (desc, child, parent) = (entry.desc, entry.child, entry.parent);
        let JointPlace::Tree { tree, link } = entry.place else { return Err(LockError::NotLockable) };
        // The weld's parent frame is where its child frame stands.
        let stands = self
            .pose_of(parent)
            .inverse()
            .compose(&self.pose_of(child))
            .compose(&Pose::new(desc.anchor_child, desc.frame_child));
        let weld = JointDesc {
            kind: JointKind::Fixed,
            anchor_parent: stands.position,
            frame_parent: stands.rotation.normalize(),
            ..desc
        };
        let Some(t) = self.trees.get_mut(tree) else { return Err(LockError::NotLockable) };
        let momenta: Vec<Sv> = t.links.iter().map(kn_articulation::Link::momentum).collect();
        let Some(l) = t.links.get_mut(link) else { return Err(LockError::NotLockable) };
        let q = core::mem::replace(&mut l.q, JointPos::None);
        l.qd = DVec3::ZERO;
        l.joint = Some((ji, weld));
        t.forward_kinematics(&self.statics);
        t.sync_velocities(&self.statics);
        t.take_momenta(&self.statics, &momenta);
        self.set_joint(ji, weld);
        self.locks.insert(ji, Lock { desc, q, hold, with });
        Ok(())
    }

    /// Unlocks a joint locked by [`World::lock_joint`]: it stands where it was locked with no rate, its bodies going
    /// on as the rigid part they were, and those locked with it ([`World::lock_joints`]) with it. Returns whether it was
    /// locked.
    pub fn unlock_joint(&mut self, joint: JointId) -> bool {
        self.unlock(self.joint_at(joint))
    }

    /// [`World::unlock_joint`] by index: every joint locked with it is let go.
    pub(super) fn unlock(&mut self, ji: usize) -> bool {
        let all = self.locked_with(ji);
        for &j in &all {
            self.unlock_one(j);
        }
        !all.is_empty()
    }

    /// Lets one joint go.
    fn unlock_one(&mut self, ji: usize) -> bool {
        let Some(lock) = self.locks.remove(&ji) else { return false };
        let Some(entry) = self.joints.get(ji) else { return false };
        self.edits += 1;
        self.lone.resident = false;
        self.explode_of(entry.child);
        let Some(JointPlace::Tree { tree, link }) = self.joints.get(ji).map(|j| j.place) else { return false };
        if let Some(t) = self.trees.get_mut(tree)
            && let Some(l) = t.links.get_mut(link)
        {
            l.q = lock.q;
            l.qd = DVec3::ZERO;
            l.joint = Some((ji, lock.desc));
            t.forward_kinematics(&self.statics);
            t.sync_velocities(&self.statics);
        }
        self.set_joint(ji, lock.desc);
        true
    }

    /// What joint `ji`, by index, is once unlocked, where it is locked.
    pub(super) fn unlocked(&self, ji: usize) -> Option<JointDesc> {
        self.locks.get(&ji).map(|lock| lock.desc)
    }

    /// Whether a joint is locked ([`World::lock_joint`]).
    #[must_use]
    pub fn is_locked(&self, joint: JointId) -> bool {
        self.locks.contains_key(&self.joint_at(joint))
    }

    /// The locked joints, in the order they were made.
    pub fn locked_joints(&self) -> impl Iterator<Item = JointId> + '_ {
        self.locks.keys().map(|&j| self.joint_id(j))
    }

    /// The effort beside its drive and spring that kept a joint still over the last step: what a friction, a brake, a
    /// valve or a stop gives, along a slider or about a hinge or ball (a ball's size). `None` for a joint that is not
    /// a hinge, slider or ball inside a tree, locked or not.
    #[must_use]
    pub fn holding_effort(&self, joint: JointId) -> Option<Effort> {
        let e = self.joints.get(self.joint_at(joint))?;
        let lock = self.as_locked(joint, 0.0)?;
        lock.effort(lock.needed(&e.load, e.drive))
    }

    /// The share of `hold` that kept a joint still over the last step ([`World::holding_effort`] over it): none where
    /// the stop it stands on did, and infinite where it needs some and `hold` is none. Locked by the same hold, it is
    /// let go past 0.95. `None` where [`World::lock_joint`] would refuse the joint's kind or the hold's.
    #[must_use]
    pub fn hold_share(&self, joint: JointId, hold: Effort) -> Option<f64> {
        let e = self.joints.get(self.joint_at(joint))?;
        let size = match hold {
            Effort::Torque(t) => t.value(),
            Effort::Force(f) => f.value(),
        };
        let lock = self.as_locked(joint, size)?;
        (lock.effort(size) == Some(hold)).then(|| lock.share(lock.needed(&e.load, e.drive)))
    }

    /// The breakaway effort of a joint's own dry friction: a hinge's or ball's torque, a slider's force; `None` for
    /// any other joint, and one closing a loop or broken.
    #[must_use]
    pub fn joint_friction(&self, joint: JointId) -> Option<Effort> {
        let lock = self.as_locked(joint, 0.0)?;
        let own = lock.desc.friction;
        lock.effort(if matches!(lock.q, JointPos::Travel(_)) { own.force.value() } else { own.torque.value() })
    }

    /// A joint's lock, or the one it would have by `hold` where it stands.
    fn as_locked(&self, joint: JointId, hold: f64) -> Option<Lock> {
        let e = self.joints.get(self.joint_at(joint))?;
        match (self.locks.get(&self.joint_at(joint)), e.place) {
            (Some(l), _) => Some(Lock { hold, ..l.clone() }),
            (None, JointPlace::Tree { tree, link }) => {
                Some(Lock { desc: e.desc, q: self.trees.get(tree)?.links.get(link)?.q, hold, with: None })
            }
            _ => None,
        }
    }

    /// Unlocks every joint whose load over the last step was past what holds it, before the coming one.
    pub(crate) fn release_locks(&mut self) {
        if self.locks.is_empty() {
            return;
        }
        let past: Vec<usize> = self
            .locks
            .iter()
            .filter(|(j, lock)| match lock.top() {
                // A function is judged once, at its first joint.
                Some(top) => top == **j && self.function_share(&self.locked_with(top)) > GIVES,
                None => self.joints.get(**j).is_some_and(|e| lock.share(lock.needed(&e.load, e.drive)) > GIVES),
            })
            .map(|(&j, _)| j)
            .collect();
        for j in past {
            self.unlock(j);
            self.wake_joint(j);
        }
    }

    /// Unlocks a joint about to be given `drive`, unless that is the drive it has or it is locked in a function, which
    /// its drives go on holding (`together.rs`).
    pub(crate) fn free_for_drive(&mut self, ji: usize, drive: Drive) {
        let (Some(lock), Some(e)) = (self.locks.get(&ji), self.joints.get(ji)) else { return };
        if lock.with.is_some() {
            return;
        }
        let (effort, damping) = match (drive, lock.desc.kind) {
            (Drive::Torque { torque, damping }, JointKind::Hinge { .. }) => (torque.value(), damping.value()),
            (Drive::Force { force, damping }, JointKind::Slider { .. }) => (force.value(), damping.value()),
            _ => return,
        };
        let same = effort.to_bits() == e.drive.to_bits()
            && kn_math::det::max(damping, 0.0).to_bits() == e.drive_damping.to_bits();
        if !same {
            self.unlock(ji);
        }
    }

    /// Drops the lock of a joint that has broken, its description its own again, and lets those locked with it go.
    pub(crate) fn drop_lock(&mut self, joint: usize) {
        for j in self.locked_with(joint).into_iter().filter(|&j| j != joint) {
            self.unlock_one(j);
        }
        // A loop joint: the function it closed, if it is locked, is another one without it.
        if let Some(l) = self.joints.get(joint).filter(|l| l.place == JointPlace::Loop) {
            let through = self.loop_path(l).into_iter().find(|j| self.locks.contains_key(j));
            if let Some(j) = through {
                self.unlock(j);
            }
        }
        if let Some(lock) = self.locks.remove(&joint)
            && let Some(e) = self.joints.get_mut(joint)
        {
            e.desc = lock.desc;
        }
    }

    /// Gives a joint's record its new description, its own kept impulses let go.
    fn set_joint(&mut self, joint: usize, desc: JointDesc) {
        if let Some(e) = self.joints.get_mut(joint) {
            e.desc = desc;
            e.lambda = [0.0; 6];
            e.before = [0.0; 6];
        }
    }

    /// Whether something else needs a tree joint to move: a coupling or an external row on it, or a loop joint one of
    /// whose bodies hangs from it and the other does not, whose loop then goes through it.
    fn moves_with_others(&self, joint: usize) -> bool {
        let coupled = self.couplings.iter().any(|c| c.terms.iter().any(|&(j, _)| j == joint));
        let driven = self
            .externals
            .iter()
            .any(|e| e.sides.iter().flatten().any(|s| matches!(s, ExternalSide::Dof { joint: j, .. } if *j == joint)));
        if coupled || driven {
            return true;
        }
        self.joints.iter().filter(|l| l.place == JointPlace::Loop).any(|l| self.loop_path(l).contains(&joint))
    }
}
