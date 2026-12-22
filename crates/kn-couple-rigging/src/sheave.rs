//! What a rope loses bending over a sheave that turns.
//!
//! A rope's wires slide on each other as it bends onto a rim and straightens off it, and the sheave's bearing drags; the
//! two are told together as the sheave's efficiency `η`, the rope's pull on its slack side over that on its tight side
//! as the sheave turns (Feyrer, *Wire Ropes*, 2nd ed., Springer 2015, on rope drives' efficiency). A crane with six
//! falls lifts with noticeably more than a sixth of its load on its winch, and lowers with less; and a hook block too
//! light for its rope will not come down by itself, which is why a crane keeps a heavy hook.
//!
//! As torque on the sheave the loss is `(1 − η) T R` for the tight side's tension `T` on the rim's radius `R`, against
//! whichever way it turns: the hinge's own dry friction, so a load also stands where it is left until the pull is that
//! far off balance.

use kn_physics::{JointFriction, JointId, RopeId, World};
use kn_units::{Meters, NewtonMeters};

/// A wire rope over a sheave on rolling bearings (DIN 15020-1).
pub const ROLLING: f64 = 0.98;
/// The same on plain bushes (DIN 15020-1).
pub const PLAIN: f64 = 0.96;

/// How far the loss moves, as a share of itself, before the hinge is told: a rope's tension trembles, and a changed
/// friction wakes a machine at rest.
const MOVED: f64 = 0.02;

/// A turning sheave's loss.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SheaveLoss {
    /// The rope.
    pub rope: RopeId,
    /// Which of the rope's sheaves it is, in order from its start.
    pub sheave: usize,
    /// The hinge it turns on.
    pub hinge: JointId,
    /// The rope's centreline radius on it.
    pub radius: Meters,
    /// The slack side's pull over the tight side's as it turns, 0 to 1.
    pub efficiency: f64,
    /// The torque the hinge has, N·m.
    set: f64,
}

impl SheaveLoss {
    /// The loss of the sheave numbered `sheave` of `rope`, turning on `hinge`.
    #[must_use]
    pub const fn new(rope: RopeId, sheave: usize, hinge: JointId, radius: Meters, efficiency: f64) -> Self {
        Self { rope, sheave, hinge, radius, efficiency, set: 0.0 }
    }

    /// The torque it turns against now.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.set)
    }

    /// Sets the hinge's friction for the coming step from the rope's tension either side of the sheave over the last.
    pub fn step(&mut self, world: &mut World) {
        let side = |span: usize, end: usize| {
            let tensions = world.rope_end_tensions(self.rope, span)?;
            Some(tensions.get(end)?.value())
        };
        // The span that comes to it ends there; the one that leaves it starts there.
        let (Some(to), Some(from)) = (side(self.sheave, 1), side(self.sheave + 1, 0)) else { return };
        let tight = kn_math::det::max(to, from);
        let loss = (1.0 - kn_math::det::clamp(self.efficiency, 0.0, 1.0)) * tight * self.radius.value();
        if (loss - self.set).abs() <= MOVED * self.set {
            return;
        }
        let friction = JointFriction { torque: NewtonMeters::new(loss), ..JointFriction::default() };
        if world.set_joint_friction(self.hinge, friction) {
            self.set = loss;
        }
    }
}
