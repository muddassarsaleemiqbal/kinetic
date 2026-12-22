//! What the demos read out.

use kn_physics::{JointId, JointMotion, World};
use kn_units::NewtonMeters;

use super::{Feeder, Train, Yard};

/// The joints and trains the HUD reads.
#[derive(Default)]
pub(crate) struct Readouts {
    /// Each loaded boom's root joint.
    pub(crate) booms: Vec<JointId>,
    /// Each break demo's root joint.
    pub(crate) breakers: Vec<JointId>,
    /// Each boom being loaded to failure.
    pub(crate) feeders: Vec<Feeder>,
    /// The tables whose legs can break.
    pub(crate) tables: Vec<super::Table>,
    /// Each gear train.
    pub(crate) trains: Vec<Train>,
    /// Each yard tug with its trailer.
    pub(crate) yards: Vec<Yard>,
}

/// A hinge's speed in rad/s (zero for anything else).
pub(crate) fn speed(world: &World, joint: JointId) -> f64 {
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { rate, .. }) => rate.value(),
        _ => 0.0,
    }
}

/// A train's motor torque at its input speed, as its drive gives it: a permanent-magnet DC motor on a fixed supply
/// follows the straight line τ = τ_stall (1 − ω/ω₀) (Hughes & Drury, *Electric Motors and Drives*, 5th ed.,
/// section 3.4), and past its no-load speed it brakes, as a generator into the supply.
pub(crate) fn motor_torque(world: &World, train: &Train) -> NewtonMeters {
    let w = speed(world, train.shafts[0]);
    train.stall * (1.0 - w / train.free_speed)
}
