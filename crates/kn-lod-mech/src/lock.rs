//! When a machine's joints are locked and let go (`docs/design/lod-mechanical.md` §4.1; the locking itself is
//! `kn-physics`, [`World::lock_joint`]).

use kn_lod_core::SimLod;
use kn_physics::{Effort, JointId, World};
use kn_units::{Newtons, Seconds};

/// The rate a joint must stay under to be still, in rad/s or m/s.
pub const LOCK_BELOW: f64 = 1e-4;
/// How long it must have been still.
pub const LOCK_AFTER: Seconds = Seconds::new(0.5);
/// The most of its hold it may use when it is locked: under the 0.95 at which it is let go, so that a joint near its
/// limit does not lock and unlock in turn.
pub const LOCK_SHARE: f64 = 0.8;

/// A lock let go sooner than this, s, was a mistake: a free joint carries nothing about its axis, so nothing says beforehand
/// what a weld there will be asked to (a wheel's hinge once its tyre's scrub on the ground twists it).
pub const HOLDS: f64 = 0.25;
/// The wait for the next lock is then this many times the last, up to a minute's.
const RETRY: f64 = 4.0;
const LONGEST: f64 = 60.0;

/// The share of its drive's effort that a joint's closed circuit takes up of a change of load, beside its friction. A
/// cylinder between two closed valves holds whatever stands on it: its oil's pressure follows the load, its rod moving
/// by the oil's compression, `Δp / K` of its length. Locked, the rod does not move and the pressure stays, so what the
/// load may change by is a matter of how far the rod would have gone: a tenth of 100 bar on oil of 1.5 GPa is 0.7 mm in a
/// metre of stroke (Merritt, *Hydraulic Control Systems*, 1967, chapter 2).
pub const TRAPPED: f64 = 0.1;

/// The arm a pin's or a ball's own dry friction turns against, m, by the force it bears: 0.1 of it on a pin 1 cm in
/// radius, a small dry steel one (Budynas and Nisbett, *Shigley's Mechanical Engineering Design*, 9th ed., 2011, table
/// 17-1's clean metals are 0.15 to 0.2). A linkage's joints seldom say their friction, and without any a tie rod would be
/// said to turn about its own line for ever.
pub const PIN: f64 = 1e-3;

/// The dry friction of a slide on its pads, of the force across it: greased steel on polyamide or bronze pads is 0.05 to
/// 0.15 (Budynas and Nisbett, table 17-1 and chapter 12's boundary-lubricated bearings). A boom's sections and an
/// outrigger's beam stand on theirs.
pub const PADS: f64 = 0.1;

/// Joints that move together, watched as one: a joint alone, or a boom's pivot with its cylinder's pins and rod.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Function {
    /// Each joint, and what holds it besides its friction, N·m or N.
    joints: Vec<(JointId, f64)>,
    /// How long they have all been still, s.
    still: f64,
    /// How long they must be still to be locked, s: [`LOCK_AFTER`], and longer after each lock that was let go within
    /// [`HOLDS`] ([`RETRY`]).
    wait: f64,
    /// How long they have been locked, s; negative while they are not.
    locked: f64,
    /// Whether someone is working it: a valve open to it, a lever moved.
    worked: bool,
}

/// A machine's joints, watched so that those standing still can be locked while it is far away.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Locker {
    /// Each joint watched, and what is said to hold it.
    joints: Vec<(JointId, f64)>,
    /// They and those that move with them, by what moves together, once they have been looked at.
    functions: Vec<Function>,
}

impl Function {
    /// Its joints with everything that holds each.
    fn holds(&self, world: &World) -> Option<Vec<(JointId, Effort)>> {
        let hold = |&(joint, held): &(JointId, f64)| {
            let (load, across) = world.joint_load(joint).map_or((0.0, 0.0), |l| {
                let mut across = l.force;
                across.x = 0.0;
                (l.force.length(), across.length())
            });
            let driven = TRAPPED * world.joint_drive(joint).map_or(0.0, size);
            Some((
                joint,
                match world.joint_friction(joint)? {
                    Effort::Torque(t) => {
                        Effort::Torque(kn_units::NewtonMeters::new(t.value() + held + driven + PIN * load))
                    }
                    Effort::Force(f) => Effort::Force(Newtons::new(f.value() + held + driven + PADS * across)),
                },
            ))
        };
        self.joints.iter().map(hold).collect()
    }

    /// Whether any of its joints has a drive.
    fn driven(&self, world: &World) -> bool {
        self.joints.iter().any(|j| world.joint_drive(j.0).is_some_and(|d| size(d) > 0.0))
    }

    /// Locks it if less than [`LOCK_SHARE`] of its hold is in use; whether it did.
    fn lock(&self, world: &mut World) -> bool {
        let Some(holds) = self.holds(world) else { return false };
        // A joint alone without a drive is let go by the first it is given; anything else is held by its drives.
        if let [(joint, hold)] = holds.as_slice()
            && !self.driven(world)
        {
            return world.hold_share(*joint, *hold).is_some_and(|share| share < LOCK_SHARE)
                && world.lock_joint(*joint, *hold).is_ok();
        }
        world.hold_share_together(&holds).is_some_and(|share| share < LOCK_SHARE) && world.lock_joints(&holds).is_ok()
    }
}

impl Locker {
    /// Watches `joints` (a machine's; those that cannot be locked are passed over as they come), each with those that
    /// move with it through a closed loop or a gear ([`World::moves_with`]).
    #[must_use]
    pub fn new(joints: &[JointId]) -> Self {
        Self { joints: joints.iter().map(|&joint| (joint, 0.0)).collect(), functions: Vec::new() }
    }

    /// Says what holds a joint still besides its own friction from now on: a brake's grip, a closed valve's relief
    /// setting on its cylinder, a latch. A joint already locked is freed first if this holds it with less.
    pub fn hold(&mut self, world: &mut World, joint: JointId, hold: Effort) {
        let value = size(hold);
        for w in self.joints.iter_mut().filter(|w| w.0 == joint) {
            w.1 = value;
        }
        for f in &mut self.functions {
            for w in f.joints.iter_mut().filter(|w| w.0 == joint) {
                if value < w.1 {
                    world.unlock_joint(joint);
                    (f.still, f.locked) = (0.0, -1.0);
                }
                w.1 = value;
            }
        }
    }

    /// Says whether someone is working a joint from now on (its valve open, its lever moved): it is let go at once, with
    /// all that move with it, and none of them is locked until none is worked.
    pub fn work(&mut self, world: &mut World, worked: impl Fn(JointId) -> bool) {
        self.gather(world);
        for f in &mut self.functions {
            f.worked = f.joints.iter().any(|j| worked(j.0));
            if f.worked
                && let Some(&(first, _)) = f.joints.first()
                && world.unlock_joint(first)
            {
                (f.still, f.locked) = (0.0, -1.0);
            }
        }
    }

    /// Looks at every joint after `dt` more, for a machine simulated at `tier`: at full detail every joint is freed; at
    /// any coarser tier one that has stood still for [`LOCK_AFTER`], with all that move with it, with less than
    /// [`LOCK_SHARE`] of its hold in use is locked. Joints the world has let go since start their wait again, a longer
    /// one if they were not locked for [`HOLDS`].
    pub fn look(&mut self, world: &mut World, tier: SimLod, dt: Seconds) {
        self.gather(world);
        for f in &mut self.functions {
            let Some(&(first, _)) = f.joints.first() else { continue };
            if tier == SimLod::Full {
                world.unlock_joint(first);
                (f.still, f.locked, f.wait) = (0.0, -1.0, LOCK_AFTER.value());
                continue;
            }
            if world.is_locked(first) {
                f.locked = f.locked.max(0.0) + dt.value();
                f.still = 0.0;
                if f.locked >= HOLDS {
                    f.wait = LOCK_AFTER.value();
                }
                continue;
            }
            if f.locked >= 0.0 {
                if f.locked < HOLDS {
                    f.wait = (f.wait * RETRY).min(LONGEST);
                }
                (f.still, f.locked) = (0.0, -1.0);
            }
            let still = !f.worked && f.joints.iter().all(|j| world.joint_speed(j.0).is_some_and(|v| v < LOCK_BELOW));
            f.still = if still { f.still + dt.value() } else { 0.0 };
            if f.still >= f.wait && f.lock(world) {
                (f.still, f.locked) = (0.0, 0.0);
            }
        }
    }

    /// Finds what moves together, from the machine as it is built, the first time it is asked.
    fn gather(&mut self, world: &World) {
        if !self.functions.is_empty() {
            return;
        }
        let watched = |j: JointId| self.joints.iter().find(|w| w.0 == j).map(|w| w.1);
        let function = |f: Vec<JointId>| Function {
            joints: f.iter().map(|&j| (j, watched(j).unwrap_or(0.0))).collect(),
            still: 0.0,
            wait: LOCK_AFTER.value(),
            locked: -1.0,
            worked: false,
        };
        let together = world.moving_together().into_iter();
        self.functions = together.filter(|f| f.iter().any(|&j| watched(j).is_some())).map(function).collect();
    }

    /// How many of its joints are locked, and how many it watches.
    #[must_use]
    pub fn locked(&self, world: &World) -> (usize, usize) {
        (self.joints.iter().filter(|w| world.is_locked(w.0)).count(), self.joints.len())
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
