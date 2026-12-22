//! A wheel's nuts that work loose, and the wheel that comes off (`damage-wear-structure.md` §4.1 item 4).
//!
//! **What holds a wheel** is friction: its studs clamp it to the hub's face with `n F`, and the face carries the load on
//! the wheel and the brake's or the drive's torque at the studs' circle by `n μ F`. Tightened as a car's are (110 N·m on
//! M12, 54 kN a stud) that is some 40 kN, more than a braked wheel ever asks for. Left hand-tight it is less than the
//! wheel's own load.
//!
//! **Once it slips.** The load stands still while the wheel turns under it, so the wheel goes round its studs' clearance
//! once a turn, `c` for each radian; and a torque past what the face holds takes it across the clearance, `2 c` when it
//! changes sides. Each slip lets every nut creep back ([`Nut::slip`]), which leaves less clamp and more slip: a wheel
//! that has begun to work loose does not stop by itself.
//!
//! **The end of it.** With no clamp left the wheel leans by the nuts' gap across the studs' circle, wobbling as it turns,
//! until the nuts have walked off their studs and nothing holds it: its hub's joint breaks and it rolls away.
//! *Simplified:* the nuts go together, and the studs, which in service often tire and break first under a loose wheel,
//! are taken to last.

use kn_physics::{JointId, JointMotion, World};
use kn_structure::Nut;
use kn_units::{Meters, NewtonMeters, Newtons, Radians};

/// A wheel's nuts, all alike.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WheelNuts {
    /// The joint its hub turns on.
    pub hub: JointId,
    /// How many there are, and one of them.
    pub count: u32,
    /// One of them.
    pub nut: Nut,
    /// The radius of the circle they stand on.
    pub circle: Meters,
    /// The friction between the wheel and its hub's face.
    pub friction: f64,
    /// The studs' clearance in the wheel, on the radius.
    pub clearance: Meters,
    /// Where the wheel stands in that clearance about its axle, `-1` to `1` (m over the clearance).
    side: f64,
}

impl WheelNuts {
    /// `count` of `nut` on the wheel that turns on `hub`, on a circle of radius `circle`, against a face with `friction`,
    /// the studs loose in their holes by `clearance`.
    #[must_use]
    pub const fn new(hub: JointId, (count, nut): (u32, Nut), circle: Meters, friction: f64, clearance: Meters) -> Self {
        Self { hub, count, nut, circle, friction, clearance, side: 0.0 }
    }

    /// What the hub's face holds by friction at the studs' circle, `n μ F`.
    #[must_use]
    pub fn holds(&self) -> Newtons {
        Newtons::new(f64::from(self.count) * self.friction * self.nut.preload().value())
    }

    /// How far the wheel can lean on its hub, the gap its nuts have left across their circle.
    #[must_use]
    pub fn lean(&self) -> Radians {
        let across = 2.0 * self.circle.value();
        Radians::new(if across > 0.0 { libm::atan(self.nut.gap().value() / across) } else { 0.0 })
    }

    /// Works them by the step `world` has just taken, with `torque` from the brake or the drive passing through them, and
    /// breaks the hub's joint once they are off; `pace` steps' worth at once, for a trial that cannot wait (1 for what
    /// it is). Returns true in the step the wheel comes off.
    pub fn step(&mut self, world: &mut World, torque: NewtonMeters, pace: f64) -> bool {
        let (Some(JointMotion::Turning { rate, .. }), Some(load)) =
            (world.joint_motion(self.hub), world.joint_load(self.hub))
        else {
            return false;
        };
        let turned = rate.value().abs() * world.settings().step.value();
        self.work(Newtons::new(libm::hypot(load.force.y, load.force.z)), torque, Radians::new(turned), pace);
        self.nut.off() && world.break_joint_now(self.hub)
    }

    /// The slip a load across the axle and a torque about it make as the wheel turns by `turned`.
    fn work(&mut self, load: Newtons, torque: NewtonMeters, turned: Radians, pace: f64) {
        let round = torque.value() / self.circle.value().max(1e-3);
        if libm::hypot(load.value(), round) <= self.holds().value() {
            return;
        }
        let c = self.clearance.value();
        // The load alone, or with the torque; past the face's hold by the torque, the studs bear on one side.
        let side = if round.abs() > self.holds().value() { round.signum() } else { self.side };
        let slip = c * (turned.value() * pace + (side - self.side).abs());
        self.side = side;
        self.nut.slip(Meters::new(slip));
    }
}
