//! A tank carried on a body (`machines-storage.md` §5.2, `docs/decisions.md` §684): its liquid is the body's rigid payload,
//! its slosh's pushes and its weight's moment act on the body each step, and what the body felt over the step sloshes it.

use kn_math::DVec3;
use kn_physics::{BodyId, Payload, World};
use kn_storage::tank::{Slosh, Tank};
use kn_units::Seconds;

/// A tank on a body, standing square to it.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CarriedTank {
    /// The tank.
    pub tank: Tank,
    body: BodyId,
    /// The tank's middle from the body's centre of mass, along its axes, m.
    at: DVec3,
    /// The liquid the body carries now, kg.
    carried: Option<f64>,
    /// The tank's middle's velocity at the last step's end, m/s.
    velocity: Option<DVec3>,
    slosh: Slosh,
}

impl CarriedTank {
    /// `tank` on `body`, its middle at `at` from the body's centre of mass along its axes.
    #[must_use]
    pub fn new(tank: Tank, body: BodyId, at: DVec3) -> Self {
        Self { tank, body, at, carried: None, velocity: None, slosh: Slosh::default() }
    }

    /// The tank's middle's velocity, world.
    fn moves(&self, world: &World) -> Option<DVec3> {
        let (pose, (v, w)) = (world.pose(self.body)?, world.velocity(self.body)?);
        Some(v + w.cross(pose.rotation * self.at))
    }

    /// Before the world's step: its liquid put on the body, where it has changed, and the slosh's part. False where the
    /// body does not carry it.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let (mass, centre, inertia) = self.tank.payload();
        let (Some(pose), Some(entry)) = (world.pose(self.body), self.moves(world)) else { return false };
        if self.carried.is_none_or(|m| (m - mass.value()).abs() > 1e-9 * mass.value()) {
            let load = Payload { mass, centre: self.at + centre, inertia };
            if !world.set_body_payload(self.body, load, entry) {
                return false;
            }
            self.carried = Some(mass.value());
        }
        self.velocity = Some(entry);
        let middle = pose.position + pose.rotation * self.at;
        for (force, point) in self.slosh.push {
            world.apply_force(self.body, pose.rotation * force, middle + pose.rotation * point);
        }
        // A moment as two forces a metre apart.
        let moment = self.slosh.moment;
        let arm = square_to(moment);
        let pull = pose.rotation * moment.cross(arm);
        world.apply_force(self.body, pull, middle + pose.rotation * arm);
        world.apply_force(self.body, -pull, middle);
        true
    }

    /// After the step of `h` under `gravity`, m/s² down: the tank sloshes under what the body felt.
    pub fn finish(&mut self, world: &World, gravity: f64, h: Seconds) {
        let (Some(before), Some(now), Some(pose)) = (self.velocity, self.moves(world), world.pose(self.body)) else {
            return;
        };
        let felt = pose.rotation.inverse() * ((now - before) / h.value() + DVec3::Y * gravity);
        self.slosh = self.tank.advance(felt, h.value());
    }

    /// What its liquid does to the body over its rigid payload's part, in the tank's frame.
    #[must_use]
    pub const fn slosh(&self) -> &Slosh {
        &self.slosh
    }
}

/// A unit vector square to `v`; any one for none.
fn square_to(v: DVec3) -> DVec3 {
    let least = if v.x.abs() <= v.y.abs().min(v.z.abs()) {
        DVec3::X
    } else if v.y.abs() <= v.z.abs() {
        DVec3::Y
    } else {
        DVec3::Z
    };
    v.cross(least).normalize_or(DVec3::X)
}
