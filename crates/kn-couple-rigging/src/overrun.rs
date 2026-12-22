//! A trailer's overrun brakes: the trailer's own push on its coupling puts them on.
//!
//! The coupling head slides in the drawbar on a damper. When the car slows, the trailer runs up on it; past a threshold
//! the head is pushed in and draws the brake rod, and the harder it pushes the harder the trailer brakes itself. The
//! figures are the rule's (Council Directive 71/320/EEC, Annex VIII, 9.2.3 and 9.3.1; UN Regulation 13, Annex 12, has the
//! same), for a trailer of weight `G`: the threshold is from 0.02 to 0.04 `G`, and with a push of no more than 0.10 `G`
//! the wheels brake with at least 0.5 `G` between them.
//!
//! So the brakes give `B = β (D − K)` for a push `D` past the threshold `K`, and slowed at `a` with its car the trailer
//! needs `D + B = m a`: the car is pushed with `D = (m a + β K) / (1 + β)`, a sixth of an unbraked trailer's push at half
//! a `g`.
//!
//! **Reversing** pushes the head in too. An automatic drum's leading shoe stands on a carrier the drum drags away as it
//! turns backward, and lets go; its first part of a turn still brakes. **The breakaway cable** is clipped to the car: a
//! trailer that comes off its ball pulls it taut, which draws the hand brake over its dead point, and then parts it.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, Drive, JointId, JointMotion, World};
use kn_units::{Kilograms, Meters, NewtonMeters, NewtonSecondsPerMeter, Newtons, Radians};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// The threshold, the middle of the rule's range, and the push at which the brakes give the rule's, over the weight.
const THRESHOLD: f64 = 0.03;
const PUSH: f64 = 0.10;
const BRAKES: f64 = 0.5;
/// The head's travel to the shoes' touch, and from there to that push, m (typical of a 100 mm stroke; estimates).
const SLACK: f64 = 0.02;
const DRAWN: f64 = 0.06;
const STROKE: f64 = 0.1;
/// How far a drum turns backward before its leading shoe has been carried off (an estimate).
const CARRIED: f64 = 0.5;
/// What the carried-off shoe still rubs with, over what it would brake with.
const DRAGS: f64 = 0.05;
/// What the hand brake puts on over the rule's 0.5: it holds a trailer on an 18 % slope with some to spare.
const HAND: f64 = 0.5;

/// The cable from the car to the trailer's hand brake.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Breakaway {
    /// The car's body and where on it the cable is clipped, in its axes, m.
    pub car: (BodyId, DVec3),
    /// The trailer's body and the lever's place on it, in its axes, m.
    pub trailer: (BodyId, DVec3),
    /// The cable's length.
    pub length: Meters,
}

/// A trailer's overrun device and the brakes it works.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Overrun {
    /// The coupling head's slide in the drawbar: a slider whose travel grows as the head is pushed in, stopped at 0 and at
    /// [`Overrun::stroke`].
    pub slide: JointId,
    /// The push it moves at.
    pub threshold: Newtons,
    /// The rod's stiffness past its slack, N/m: the push over the threshold per metre drawn.
    pub rod: f64,
    /// The damper's.
    pub damping: NewtonSecondsPerMeter,
    /// Each wheel's brake torque per newton in the rod, m.
    pub gain: f64,
    /// The cable, if it has one.
    pub cable: Option<Breakaway>,
    /// The torque the hand brake holds each wheel with once it is drawn.
    pub hand: NewtonMeters,
    drawn: bool,
    /// How far the drums have turned backward since they last went forward, up to where the shoe is carried off, rad.
    back: f64,
}

impl Overrun {
    /// The device for a trailer of mass `towed` on `wheels` braked wheels of loaded radius `radius`, its head on `slide`.
    #[must_use]
    pub fn new(slide: JointId, towed: Kilograms, wheels: u32, radius: Meters) -> Self {
        let weight = G * towed.value();
        let rod = (PUSH - THRESHOLD) * weight / DRAWN;
        let each = radius.value() / f64::from(wheels.max(1));
        Self {
            slide,
            threshold: Newtons::new(THRESHOLD * weight),
            rod,
            // Critical for the trailer on its rod.
            damping: NewtonSecondsPerMeter::new(2.0 * det::sqrt(rod * towed.value())),
            gain: BRAKES / (PUSH - THRESHOLD) * each,
            cable: None,
            hand: NewtonMeters::new(HAND * BRAKES * weight * each),
            drawn: false,
            back: 0.0,
        }
    }

    /// The same with a breakaway cable.
    #[must_use]
    pub const fn with_cable(mut self, cable: Breakaway) -> Self {
        self.cable = Some(cable);
        self
    }

    /// How far the head slides.
    #[must_use]
    pub const fn stroke() -> Meters {
        Meters::new(STROKE)
    }

    /// Whether the hand brake is drawn.
    #[must_use]
    pub const fn hand_drawn(&self) -> bool {
        self.drawn
    }

    /// Draws the hand brake or lets it off.
    pub const fn draw_hand(&mut self, on: bool) {
        self.drawn = on;
    }

    /// Sets the damper for the coming step and gives the torque each of the trailer's wheels is braked with over it, its
    /// drums having turned by `turned` since the last (forward positive).
    pub fn step(&mut self, world: &mut World, turned: Radians) -> NewtonMeters {
        self.pull_cable(world);
        let turned = turned.value();
        self.back = if turned > 0.0 { 0.0 } else { det::min(self.back - turned, CARRIED) };
        let Some(JointMotion::Sliding { travel, .. }) = world.joint_motion(self.slide) else {
            return if self.drawn { self.hand } else { NewtonMeters::default() };
        };
        let pulled = det::max(travel.value() - SLACK, 0.0) * self.rod;
        // The rod's spring at the step's end, as far as the head's own speed says.
        let soon = if pulled > 0.0 { self.rod * world.settings().step.value() } else { 0.0 };
        let push = Drive::Force {
            force: Newtons::new(-(self.threshold.value() + pulled)),
            damping: NewtonSecondsPerMeter::new(self.damping.value() + soon),
        };
        world.set_joint_drive(self.slide, push);
        // The shoe is carried off over the last half of the way.
        let off = det::clamp(2.0 * self.back / CARRIED - 1.0, 0.0, 1.0);
        let shoes = pulled * self.gain * (1.0 - (1.0 - DRAGS) * off);
        NewtonMeters::new(if self.drawn { det::max(shoes, self.hand.value()) } else { shoes })
    }

    /// Draws the hand brake if the car has left the trailer by the cable's length, and parts the cable.
    fn pull_cable(&mut self, world: &World) {
        let Some(cable) = self.cable else { return };
        let at = |(body, point): (BodyId, DVec3)| world.pose(body).map(|p| p.transform_point(point));
        let (Some(car), Some(lever)) = (at(cable.car), at(cable.trailer)) else { return };
        if car.distance(lever) > cable.length.value() {
            (self.cable, self.drawn) = (None, true);
        }
    }
}
