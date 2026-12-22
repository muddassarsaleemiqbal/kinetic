//! When a machine's joints are locked and let go (`docs/design/lod-mechanical.md` §4.1; the locking itself is
//! `kn-physics`, [`World::lock_joint`]).

use kn_lod_core::SimLod;
use kn_physics::{Effort, JointId, JointMotion, World};
use kn_units::{Newtons, Seconds};

/// The rate a joint must stay under to be still, in rad/s or m/s.
pub const LOCK_BELOW: f64 = 1e-4;
/// How long it must have been still.
pub const LOCK_AFTER: Seconds = Seconds::new(0.5);
/// The most of its hold it may use when it is locked: under the 0.95 at which it is let go, so that a joint near its
/// limit does not lock and unlock in turn.
pub const LOCK_SHARE: f64 = 0.8;

/// One joint watched.
#[derive(Clone, Debug)]
struct Watched {
    joint: JointId,
    /// What holds it besides its friction, N·m or N.
    held: f64,
    /// How long it has been still, s.
    still: f64,
}

/// A machine's joints, watched so that those standing still can be locked while it is far away.
#[derive(Clone, Debug, Default)]
pub struct Locker {
    joints: Vec<Watched>,
}

impl Locker {
    /// Watches `joints` (a machine's; those that cannot be locked are passed over as they come).
    #[must_use]
    pub fn new(joints: &[JointId]) -> Self {
        Self { joints: joints.iter().map(|&joint| Watched { joint, held: 0.0, still: 0.0 }).collect() }
    }

    /// Says what holds a joint still besides its own friction from now on: a brake's grip, a closed valve's relief
    /// setting on its cylinder, a latch. A joint already locked is freed first if this holds it with less.
    pub fn hold(&mut self, world: &mut World, joint: JointId, hold: Effort) {
        let value = size(hold);
        for w in self.joints.iter_mut().filter(|w| w.joint == joint) {
            if value < w.held {
                world.unlock_joint(joint);
                w.still = 0.0;
            }
            w.held = value;
        }
    }

    /// Looks at every joint after `dt` more, for a machine simulated at `tier`: at full detail every joint is freed; at
    /// any coarser tier one that has stood still for [`LOCK_AFTER`] with less than [`LOCK_SHARE`] of its hold in use is
    /// locked. Joints the world has let go since start their wait again.
    pub fn look(&mut self, world: &mut World, tier: SimLod, dt: Seconds) {
        for w in &mut self.joints {
            if tier == SimLod::Full {
                world.unlock_joint(w.joint);
                w.still = 0.0;
                continue;
            }
            if world.is_locked(w.joint) {
                w.still = 0.0;
                continue;
            }
            let still = match world.joint_motion(w.joint) {
                Some(JointMotion::Turning { rate, .. }) => rate.value().abs() < LOCK_BELOW,
                Some(JointMotion::Sliding { rate, .. }) => rate.value().abs() < LOCK_BELOW,
                None => false,
            };
            w.still = if still { w.still + dt.value() } else { 0.0 };
            if w.still < LOCK_AFTER.value() {
                continue;
            }
            let Some(friction) = world.joint_friction(w.joint) else { continue };
            let hold = match friction {
                Effort::Torque(t) => Effort::Torque(kn_units::NewtonMeters::new(t.value() + w.held)),
                Effort::Force(f) => Effort::Force(Newtons::new(f.value() + w.held)),
            };
            if world.hold_share(w.joint, hold).is_some_and(|share| share < LOCK_SHARE)
                && world.lock_joint(w.joint, hold).is_ok()
            {
                w.still = 0.0;
            }
        }
    }

    /// How many of its joints are locked, and how many it watches.
    #[must_use]
    pub fn locked(&self, world: &World) -> (usize, usize) {
        (self.joints.iter().filter(|w| world.is_locked(w.joint)).count(), self.joints.len())
    }
}

/// An effort's size, N·m or N.
fn size(effort: Effort) -> f64 {
    match effort {
        Effort::Torque(t) => t.value().abs(),
        Effort::Force(f) => f.value().abs(),
    }
}

#[cfg(test)]
mod tests;
