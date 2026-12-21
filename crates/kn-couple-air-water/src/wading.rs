//! Water an engine breathes in when its machine wades (`air-water-hydro.md` §7; plan 1.23): its intake's mouth sampled
//! against the water's surface each step, the water held in its duct and airbox and then drawn into each cylinder on
//! its intake stroke ([`kn_flood::hydrolock`]), and a cylinder that has drawn more than its clearance volume stopping
//! the crank with a one-sided row on the crank's hinge where its rising piston meets the water.
//!
//! The engine is a four-stroke with its cylinders fired evenly: the crank's hinge angle is 0 with the first cylinder
//! at top dead centre of its compression stroke, and cylinder `i` reaches that point `4π i / n` later, so it ends its
//! intake stroke at bottom dead centre `π` before. Each time the hinge passes that angle the cylinder draws all the
//! water waiting at the ports. If that locks it, the stop is set `π − θ_s` further on, `θ_s` the angle before top dead
//! centre where the piston meets the water; the row holds whatever torque the crank brings, and the rod's force at
//! that angle is weighed against its buckling load, past which the rod is bent. The engine's own torque is the
//! caller's, through the hinge's drive.

use kn_flood::{Cylinder, Induction, Intake};
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointId, JointMotion, RowSide, World};
use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared, NewtonMeters, Newtons, Pascals, Radians,
    Seconds,
};

/// A four-stroke's cycle, two turns of the crank.
const CYCLE: f64 = 4.0 * core::f64::consts::PI;

/// An engine's intake on a wading machine, and the crank its cylinders turn.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct EngineIntake {
    /// The body the mouth is on.
    pub body: BodyId,
    /// The crank's hinge.
    pub crank: JointId,
    /// The mouth, the body's axes about its centre of mass.
    pub intake: Intake,
    /// The water in the intake path.
    pub induction: Induction,
    /// One cylinder.
    pub cylinder: Cylinder,
    /// How many, fired evenly.
    pub cylinders: u32,
    /// A connecting rod's buckling load.
    pub rod_limit: Newtons,
    last: Option<f64>,
    lock: Option<Lock>,
}

/// A cylinder locked by water.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lock {
    /// Which cylinder, from 0.
    pub cylinder: u32,
    /// The water it drew.
    pub water: CubicMeters,
    /// Its crank angle before top dead centre where the piston meets the water.
    pub before: Radians,
    /// The crank's hinge angle where it stops.
    pub at: Radians,
    /// The rod's force at the last step, compression positive.
    pub rod: Newtons,
    /// Whether the rod's force has passed its buckling load.
    pub bent: bool,
    row: ExternalRowId,
}

impl EngineIntake {
    /// `cylinders` of `cylinder` on `crank`, breathing through `intake` on `body` past a duct and airbox holding
    /// `trap`, each rod buckling at `rod_limit`.
    #[must_use]
    pub fn new(
        (body, crank): (BodyId, JointId),
        intake: Intake,
        trap: CubicMeters,
        (cylinder, cylinders): (Cylinder, u32),
        rod_limit: Newtons,
    ) -> Self {
        let induction = Induction::new(trap);
        Self { body, crank, intake, induction, cylinder, cylinders, rod_limit, last: None, lock: None }
    }

    /// The lock, once a cylinder has drawn too much water.
    #[must_use]
    pub fn lock(&self) -> Option<Lock> {
        self.lock
    }

    /// Samples the water at the mouth for the coming step, its surface height at a point's `(x, z)` `surface`, the
    /// manifold `vacuum` below the air outside, in water of `density` under `gravity`; draws the water waiting into
    /// each cylinder whose intake stroke ended since the last call, and stops the crank if one locks. Returns
    /// `false`, doing nothing, for a body or a crank the world does not have.
    pub fn sample(
        &mut self,
        world: &mut World,
        surface: &impl Fn(DVec3) -> Meters,
        vacuum: Pascals,
        water: (KilogramsPerCubicMeter, MetersPerSecondSquared),
    ) -> bool {
        let (Some(pose), Some(JointMotion::Turning { angle, .. })) =
            (world.pose(self.body), world.joint_motion(self.crank))
        else {
            return false;
        };
        let theta = angle.value();
        if let Some(lock) = self.lock.as_mut() {
            let held = world.external_row_force(lock.row).unwrap_or(0.0);
            lock.rod = self.cylinder.rod_force(NewtonMeters::new(held), lock.before);
            lock.bent |= lock.rod.value() > self.rod_limit.value();
            self.last = Some(theta);
            return true;
        }
        let pose = (pose.position, pose.rotation);
        let mouth = pose.0 + pose.1 * self.intake.mouth().centre;
        let inflow = self.intake.inflow(pose, surface(mouth), vacuum, water);
        self.induction.fill(inflow, Seconds::new(world.settings().step.value()));
        let last = self.last.replace(theta).unwrap_or(theta);
        for i in 0..self.cylinders {
            let end = CYCLE * f64::from(i) / f64::from(self.cylinders.max(1)) - core::f64::consts::PI;
            let (before, after) = (((last - end) / CYCLE).floor(), ((theta - end) / CYCLE).floor());
            if after <= before {
                continue;
            }
            let drawn = self.induction.draw();
            let Some(stop) = self.cylinder.stop(drawn) else { continue };
            let at = end + CYCLE * after + core::f64::consts::PI - stop.value();
            let side = RowSide::Joint { joint: self.crank, j: -DVec3::X };
            let gap = (at - theta).max(0.0);
            let Ok(row) = world.add_external_row(&[side], ExternalKind::Unilateral { gap }) else { return false };
            let (rod, bent) = (Newtons::new(0.0), false);
            self.lock = Some(Lock { cylinder: i, water: drawn, before: stop, at: Radians::new(at), rod, bent, row });
            break;
        }
        true
    }

    /// Drains the cylinders and frees the crank (a mechanic's work, or a test's), the water in the path left as it is.
    pub fn drain(&mut self, world: &mut World) {
        if let Some(lock) = self.lock.take() {
            world.remove_external_row(lock.row);
        }
    }
}

#[cfg(test)]
mod tests;
