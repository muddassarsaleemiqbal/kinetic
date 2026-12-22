//! An engine's block in the world, on its mounts (`docs/design/machines-engines.md` §3.4, `M-MOUNT`).
//!
//! The block is a body hung from the machine's frame by its placed isolators ([`World::add_mounting`]), and its crank a
//! body on a hinge in it. What the engine does to the block reaches it by two ways:
//!
//! - **Roll:** the crank's drive ([`kn_engine::engine::Outputs::torque`]) is a torque between the crank and the block,
//!   so the hinge gives the block its opposite with nothing added here: every firing's pulse, the pistons' inertia and
//!   friction. The rest of the crank's torque goes out through what it drives, and the block leans against its mounts
//!   by the torque it delivers.
//! - **Shaking and rocking:** the pistons' unbalanced forces and couples ([`Wrench`]) push the block itself;
//!   [`EngineBlock::shake`] applies them for the coming step, each the mean over it.
//!
//! The mounts pass the frame what is left ([`World::mount_forces`]): well above the block's own frequencies on them, a
//! small part of the shaking (Den Hartog, *Mechanical Vibrations*, 4th ed., 1956, section 2.12); near them, as a cold
//! engine passes on its way to idle, more than all of it.

use kn_engine::crank::Wrench;
use kn_math::DVec3;
use kn_physics::{BodyId, Pose, World};

/// An engine's block and where its crank lies in it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EngineBlock {
    /// The block.
    pub body: BodyId,
    /// The crank's middle and axes in the block's coordinates: `x` the axis the crank turns about, `y` up between the
    /// banks, `z` then toward the left bank (`x` points from the engine's front to its flywheel, a crank turning
    /// clockwise seen from the front).
    pub crank: Pose,
}

impl EngineBlock {
    /// Pushes the block with the pistons' unbalanced forces and couples for the coming step. The roll is left out: the
    /// crank's hinge gives it (module documentation).
    pub fn shake(&self, world: &mut World, wrench: &Wrench) {
        let Some(pose) = world.pose(self.body) else { return };
        let crank = pose.compose(&self.crank);
        let turned = |v: DVec3| crank.rotation * v;
        world.apply_force(self.body, turned(DVec3::new(0.0, wrench.vertical, wrench.lateral)), crank.position);
        // A couple `M` as two opposite forces `F` a metre apart along `r`: `r × F = M` with `F = M × r`, `r ⟂ M`. Both
        // couples lie across the crank, so `r` is its axis.
        let couple = turned(DVec3::new(0.0, wrench.yaw, wrench.pitch));
        if couple != DVec3::ZERO {
            let arm = turned(DVec3::X);
            let force = couple.cross(arm);
            world.apply_force(self.body, force, crank.position + arm * 0.5);
            world.apply_force(self.body, -force, crank.position - arm * 0.5);
        }
    }
}

#[cfg(test)]
mod tests;
