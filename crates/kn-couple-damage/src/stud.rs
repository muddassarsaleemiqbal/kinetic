//! A ball joint worn loose in its socket until its stud pulls out (`damage-wear-wear-faults.md` §2.4 item 2): the load the
//! world puts on it and the way its two sides turn on one another wear its [`BallStud`]; the play they open is the joint's own
//! ([`World::set_joint_clearance`]), and once the pull along the stud passes what the worn lip still holds, the joint
//! parts ([`World::break_joint_now`]).

use kn_math::DVec3;
use kn_physics::{JointId, World};
use kn_units::{Meters, Newtons, Radians};
use kn_wear::BallStud;

/// The play, over a new one's, a ball joint knocks from.
const LOOSE: f64 = 2.0;
/// The growth of its play, as a share, that its joint is told of.
const TOLD: f64 = 0.02;

/// A ball joint's stud and socket.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WornStud {
    /// The ball joint it is.
    pub joint: JointId,
    /// The ball and its socket.
    pub stud: BallStud,
    /// The way out of the socket, a unit vector in the joint's frame: the way the pull that parts it points.
    pub out: DVec3,
    /// The play its joint has, m: none while it is as good as new.
    play: f64,
}

impl WornStud {
    /// The stud of the ball joint `joint`, which leaves its socket along `out` in the joint's frame, as the load on its child
    /// pulls.
    #[must_use]
    pub const fn new(joint: JointId, stud: BallStud, out: DVec3) -> Self {
        Self { joint, stud, out, play: 0.0 }
    }

    /// Wears it by the step `world` has just taken, gives its joint the play it has, and parts it if it is pulled harder
    /// than its lip holds. True in the step it parts.
    pub fn step(&mut self, world: &mut World) -> bool {
        let (Some((a, b)), Some(load)) = (world.joint_bodies(self.joint), world.joint_load(self.joint)) else {
            return false;
        };
        if world.is_broken(self.joint) {
            return false;
        }
        let spin = |body| world.velocity(body).map_or(DVec3::ZERO, |(_, w)| w);
        let turned = (spin(a) - spin(b)).length() * world.settings().step.value();
        self.stud.bush.turn(Newtons::new(load.force.length()), Radians::new(turned));
        if load.force.dot(self.out) > self.stud.holds().value() {
            return world.break_joint_now(self.joint);
        }
        let clearance = self.stud.bush.clearance_now().value();
        if clearance >= LOOSE * self.stud.bush.clearance.value()
            && clearance > (1.0 + TOLD) * self.play
            && world.set_joint_clearance(self.joint, Meters::new(clearance))
        {
            self.play = clearance;
        }
        false
    }

    /// The play its joint has now: none while it is as good as new.
    #[must_use]
    pub const fn play(&self) -> Meters {
        Meters::new(self.play)
    }
}
