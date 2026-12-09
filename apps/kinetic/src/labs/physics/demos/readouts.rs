//! What the demos read out, and the one thing they do before each step: the gear trains' motors.

use kn_physics::{JointId, JointMotion, World};
use kn_units::NewtonMeters;

use super::Train;

/// The joints and trains the HUD reads.
#[derive(Default)]
pub(in crate::labs::physics) struct Readouts {
    /// Each loaded boom's root joint.
    pub(in crate::labs::physics) booms: Vec<JointId>,
    /// Each break demo's root joint.
    pub(in crate::labs::physics) breakers: Vec<JointId>,
    /// Each gear train.
    pub(in crate::labs::physics) trains: Vec<Train>,
}

/// A hinge's speed in rad/s (zero for anything else).
pub(in crate::labs::physics) fn speed(world: &World, joint: JointId) -> f64 {
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { rate, .. }) => rate.value(),
        _ => 0.0,
    }
}

/// A train's motor torque at its input speed: a permanent-magnet DC motor's straight torque-speed line,
/// τ = τ_stall (1 − ω/ω₀) (Hughes & Drury, *Electric Motors and Drives*, 5th ed., section 3.4), never negative.
pub(in crate::labs::physics) fn motor_torque(world: &World, train: &Train) -> NewtonMeters {
    let w = speed(world, train.shafts[0]);
    let fraction = (1.0 - w / train.free_speed).clamp(0.0, 1.0);
    train.stall * fraction
}

/// Sets each train's motor torque from its input speed.
pub(in crate::labs::physics) fn before_step(world: &mut World, readouts: &Readouts) {
    for train in &readouts.trains {
        let torque = motor_torque(world, train);
        world.set_drive(train.shafts[0], torque);
    }
}
