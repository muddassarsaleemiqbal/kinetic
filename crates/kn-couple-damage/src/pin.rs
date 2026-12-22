//! A hinge's pin worn loose in its bush (`damage-wear-wear-faults.md` §2.4): the load the world puts on the hinge and the
//! way it turns wear its [`Bush`] by Archard's law, and the clearance they open is the joint's own play
//! ([`World::set_joint_clearance`]), so a worn boom knocks where its load reverses. It rubs by the load too
//! ([`World::set_joint_bearing`]), three times as hard dry as greased.
//!
//! A pin as good as new has no play worth a joint of its own: it stays a hinge until its clearance is twice the new one,
//! where a workshop would call it worn (`kn-fault`). From there its play follows its wear.

use kn_physics::{JointId, JointMotion, PlainBearing, World};
use kn_units::{Meters, Newtons, Radians};
use kn_wear::Bush;

/// The clearance, over the new one, a pin is worn out at and has play from.
const LOOSE: f64 = 2.0;
/// The growth of its clearance, as a share, that its joint is told of.
const TOLD: f64 = 0.02;

/// A hinge's pin and bush.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WornPin {
    /// The hinge it is.
    pub joint: JointId,
    /// The bush.
    pub bush: Bush,
    /// The hinge's angle at the last step.
    angle: Option<f64>,
    /// The clearance its joint has, m: none while it is as good as new.
    play: f64,
}

impl WornPin {
    /// The pin of the hinge `joint` in `bush`.
    #[must_use]
    pub const fn new(joint: JointId, bush: Bush) -> Self {
        Self { joint, bush, angle: None, play: 0.0 }
    }

    /// Wears it by the step `world` has just taken, and gives its joint the play it has; returns the depth worn. A hinge
    /// that has broken wears no more.
    pub fn step(&mut self, world: &mut World) -> Meters {
        let (Some(JointMotion::Turning { angle, .. }), Some(load)) =
            (world.joint_motion(self.joint), world.joint_load(self.joint))
        else {
            self.angle = None;
            return Meters::new(0.0);
        };
        let now = angle.value();
        let turned =
            self.angle.map_or(0.0, |was| (now - was + core::f64::consts::PI).rem_euclid(core::f64::consts::TAU));
        let turned = if self.angle.is_some() { turned - core::f64::consts::PI } else { 0.0 };
        self.angle = Some(now);
        let rubs = PlainBearing { radius: self.bush.diameter * 0.5, friction: self.bush.friction_now() };
        if world.joint_bearing(self.joint) != Some(rubs) {
            world.set_joint_bearing(self.joint, Some(rubs));
        }
        // The joint's x axis is the pin's: what presses the bush is the force across it.
        let across = libm::hypot(load.force.y, load.force.z);
        let worn = self.bush.turn(Newtons::new(across), Radians::new(turned));
        let clearance = self.bush.clearance_now().value();
        if clearance >= LOOSE * self.bush.clearance.value()
            && clearance > (1.0 + TOLD) * self.play
            && world.set_joint_clearance(self.joint, Meters::new(clearance))
        {
            self.play = clearance;
        }
        worn
    }

    /// The play its joint has now: none while it is as good as new.
    #[must_use]
    pub const fn play(&self) -> Meters {
        Meters::new(self.play)
    }
}
