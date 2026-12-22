//! A hinged door in the world (`damage-wear-impacts.md` §6; `kn_impact::closure`): held shut by its latch until a crash pulls
//! the striker past what its catch holds, and held in its opening by the frame that racked round it.
//!
//! - **The latch** is a stiff spring on the door's hinge, at the catch it is on. What it carries across the striker is the
//!   spring's own torque over the door's width. Along the vehicle the hinge carries the door in the solver, where in a car the
//!   hinges and the striker share it, so half of that is counted on the striker.
//! - **The frame's pinch** is a dry friction on the hinge, [`Opening::drag`] at the latch's edge, for as long as the edge is
//!   in the frame. A hand, a pry bar or a rescue spreader has to pull past it.

use kn_impact::{Catch, Latch, Opening};
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, JointId, JointMotion, RowSide, World};
use kn_units::{Meters, Newtons, Radians};

/// The latch's and its pillar's stiffness across the striker, N/m, and damping, N·s/m: 9 kN for 3 mm, near critical for a door
/// of some 25 kg.
const STIFF: (f64, f64) = (3.0e6, 8.0e3);
/// The most the latch's spring gives, N: past any catch, which is let go of first.
const MOST: f64 = 1.0e5;
/// How near shut a door has to swing for its latch to catch, rad.
const SHUT: f64 = 1.0e-3;

/// A hinged door, its latch and its opening.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Closure {
    /// The vehicle, and which way is along it, its own axes.
    pub vehicle: (BodyId, DVec3),
    /// Its hinge, turning up from 0 as it opens.
    pub hinge: JointId,
    /// Its latch.
    pub latch: Latch,
    /// Its opening.
    pub opening: Opening,
    /// How far it stands open on the safety catch.
    pub ajar: Radians,
    /// The opening's corners as they stand now, in order round it, in any one frame.
    pub corners: [DVec3; 4],
    /// The striker's load at the last step, along the vehicle and across.
    pub load: [Newtons; 2],
    /// Whether the handle is held, which lets go of the striker.
    pub handle: bool,
    /// Whether the latch is on the striker.
    caught: bool,
    held: Option<ExternalRowId>,
    rub: Option<ExternalRowId>,
}

impl Closure {
    /// A door shut on its full catch in a square opening.
    #[must_use]
    pub fn new(vehicle: (BodyId, DVec3), hinge: JointId, latch: Latch, opening: Opening) -> Self {
        let [w, h] = opening.door.map(|side| side.value() + 2.0 * opening.gap.value());
        let corners = [DVec3::ZERO, DVec3::X * w, DVec3::new(w, h, 0.0), DVec3::Y * h];
        // The safety catch stands it ajar by about 6 mm at its edge (estimated from cars' doors).
        let ajar = Radians::new(6e-3 / opening.door[0].value().max(1e-3));
        let load = [Newtons::new(0.0); 2];
        Self { vehicle, hinge, latch, opening, ajar, corners, load, handle: false, caught: true, held: None, rub: None }
    }

    /// Shears its frame: its head `by` along towards the latch, its height kept.
    pub fn rack(&mut self, by: Meters) {
        for corner in self.corners.iter_mut().skip(2) {
            corner.x += by.value();
        }
    }

    /// Whether its frame pinches it.
    #[must_use]
    pub fn jammed(&self) -> bool {
        self.opening.room(self.corners).value() < 0.0
    }

    /// How far it stands open; nothing for a hinge not in `world`.
    #[must_use]
    pub fn swung(&self, world: &World) -> Radians {
        match world.joint_motion(self.hinge) {
            Some(JointMotion::Turning { angle, .. }) => angle,
            _ => Radians::new(0.0),
        }
    }

    /// Before a step: reads what the last put on the striker, lets go of a catch loaded past its strength, and sets the latch's
    /// spring and the frame's pinch for the next.
    ///
    /// # Errors
    ///
    /// As [`World::add_external_row`]'s, for a hinge not in `world`.
    pub fn prepare(&mut self, world: &mut World) -> Result<(), JointError> {
        let width = self.opening.door[0].value();
        let across = self.held.and_then(|row| world.external_row_force(row)).unwrap_or(0.0) / width;
        let along = self.along(world);
        self.load = [Newtons::new(0.5 * along), Newtons::new(across.abs())];
        let _ = self.latch.pull(self.load[0], self.load[1]);
        let swung = self.swung(world).value();
        // A latch that is whole catches the striker again when the door is shut on it.
        self.caught = !self.handle && self.latch.catch != Catch::Open && (self.caught || swung < SHUT);
        self.hold(world, swung, width)?;
        let cap = self.opening.drag(self.corners, Radians::new(swung)).value() * width;
        Self::set(world, &mut self.rub, self.hinge, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 })
    }

    /// What the hinge carries along the vehicle, N.
    fn along(&self, world: &World) -> f64 {
        let (Some(load), Some(frame)) = (world.joint_load(self.hinge), world.joint_frame(self.hinge)) else {
            return 0.0;
        };
        let ahead = world.pose(self.vehicle.0).map_or(self.vehicle.1, |p| p.rotation * self.vehicle.1);
        (frame.rotation * load.force).dot(ahead).abs()
    }

    /// The latch's spring for the next step, none while it is off the striker.
    fn hold(&mut self, world: &mut World, swung: f64, width: f64) -> Result<(), JointError> {
        if !self.caught {
            if let Some(row) = self.held.take() {
                world.remove_external_row(row);
            }
            return Ok(());
        }
        let at = if self.latch.catch == Catch::Full { 0.0 } else { self.ajar.value() };
        let (k, c) = (STIFF.0 * width * width, STIFF.1 * width * width);
        // It holds the door in; its seal and stop hold it out, which the hinge's limit does.
        let kind =
            ExternalKind::Compliant { stiffness: k, damping: c, position: swung - at, least: -MOST * width, most: 0.0 };
        Self::set(world, &mut self.held, self.hinge, kind)
    }

    /// Puts `kind` on the hinge's own row, adding it the first time.
    fn set(
        world: &mut World,
        row: &mut Option<ExternalRowId>,
        joint: JointId,
        kind: ExternalKind,
    ) -> Result<(), JointError> {
        if let Some(id) = *row {
            world.set_external_row(id, kind);
        } else {
            *row = Some(world.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], kind)?);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
