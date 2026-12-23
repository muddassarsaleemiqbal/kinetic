//! A coupling set down on its ball and never latched, and what becomes of the trailer when it jumps off (`docs/catalogue/towing.md`,
//! `trailer_coupling`).
//!
//! The coupling's cup sits over the ball, so the ball still pulls it, pushes it and carries it: on a level road nothing shows. Only the latch
//! holds it down. Where the nose would lift, off a bump or by its load, the force that a latch would hold it with parts the two instead: the
//! trailer's nose, turning about its axle, and the car's tail, turning about its middle. Once the cup's rim is past the ball's middle it is off. Then the cable from the car, if it was clipped on, pulls the hand brake as it
//! parts ([`Breakaway`]), and if it wasn't, the trailer rolls on by itself.

use kn_couple_rigging::{Breakaway, Overrun};
use kn_math::DVec3;
use kn_physics::{BodyId, JointId, World};
use kn_units::Meters;

/// How far a coupling must rise until its rim is over the middle of a 50 mm ball, and the ball's pull slides it off, m: the rim hangs a
/// quarter of the ball under its middle (an estimate from the look of them).
const CLEARS: f64 = 0.0125;
/// How far the car can leave it before the cable is taut, m.
const CABLE: f64 = 0.8;
/// The group its bodies meet the car's by once it is off.
const FREE: u32 = 2;

/// How a trailer was coupled up.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Latch {
    /// As it should be.
    #[default]
    Shut,
    /// Its latch left open, the breakaway cable clipped on.
    Open,
    /// Its latch left open, and the cable left off too.
    Bare,
}

impl Latch {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Shut => Self::Open,
            Self::Open => Self::Bare,
            Self::Bare => Self::Shut,
        }
    }

    /// What it is called.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Shut => "latched on its ball",
            Self::Open => "its coupling NOT LATCHED, its cable clipped on",
            Self::Bare => "its coupling NOT LATCHED, its cable left off",
        }
    }
}

/// What a trailer that is off its ball does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Adrift {
    /// How far its coupling is from the ball, m.
    pub gap: f64,
    /// How fast it rolls, m/s.
    pub speed: f64,
    /// Whether the cable has pulled its hand brake on.
    pub braked: bool,
}

/// The coupling on its ball.
#[derive(Clone, Copy, Debug)]
pub(super) struct Coupling {
    /// The ball, and where it is on the car.
    pub ball: JointId,
    pub car: (BodyId, DVec3),
    /// The head on the trailer's drawbar.
    pub head: BodyId,
    pub latch: Latch,
    /// The mass that its nose and the car's tail part with, kg.
    pub nose: f64,
    /// How far it has risen, m, and how fast it does.
    risen: [f64; 2],
    pub off: bool,
}

impl Coupling {
    pub const fn new(ball: JointId, car: (BodyId, DVec3), head: BodyId, (latch, nose): (Latch, f64)) -> Self {
        Self { ball, car, head, latch, nose, risen: [0.0; 2], off: false }
    }

    /// The cable of a trailer whose hand brake's lever is at `lever` on its body, where it was clipped on.
    pub fn cable(&self, overrun: Overrun, lever: (BodyId, DVec3)) -> Overrun {
        match self.latch {
            Latch::Bare => overrun,
            _ => overrun.with_cable(Breakaway { car: self.car, trailer: lever, length: Meters::new(CABLE) }),
        }
    }

    /// Lets it rise for a step of `dt` s where the ball would have to hold it down, and takes it off once it has cleared. Whether it did now.
    pub fn step(&mut self, world: &mut World, dt: f64) -> bool {
        if self.off || self.latch == Latch::Shut {
            return false;
        }
        let (Some(load), Some(frame)) = (world.joint_load(self.ball), world.joint_frame(self.ball)) else {
            return false;
        };
        let held = -(frame.rotation * load.force).y;
        let [high, rate] = &mut self.risen;
        *rate += held / self.nose * dt;
        *high += *rate * dt;
        if *high <= 0.0 {
            self.risen = [0.0; 2];
            return false;
        }
        self.off = *high > CLEARS && world.break_joint_now(self.ball);
        self.off
    }

    /// Has `bodies`, the trailer's, meet the car's.
    pub fn free(world: &mut World, bodies: impl IntoIterator<Item = BodyId>) {
        for body in bodies {
            world.set_group(body, FREE);
        }
    }

    /// How far it is from its ball, m.
    pub fn gap(&self, world: &World) -> f64 {
        let (Some(car), Some(head)) = (world.pose(self.car.0), world.pose(self.head)) else { return 0.0 };
        car.transform_point(self.car.1).distance(head.position)
    }
}
