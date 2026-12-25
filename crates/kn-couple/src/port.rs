//! The glue between a network's mechanical port and a joint of the multibody world (`docs/decisions.md`, entry 4).
//!
//! Each step: the port is told where the joint is and how fast it moves; the network solves; its drive line
//! (an effort that falls straight with the rate) goes to the joint, which the multibody solver applies
//! implicitly; after the world steps, the port is told the joint's new position and its mean rate over the step,
//! and the network commits.

use kn_net_core::{Element, Handle, Network, PortDrive, PortMotion, PortRates, Scalar};
use kn_physics::{Drive, JointId, JointMotion, World};
use kn_units::{Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons};
use kn_units::{Radians, RadiansPerSecond};

/// Where joints are and how fast they move: the world's own, or another solver's stepping the same bodies (the
/// implicit machine step's spike in `kn-stress`).
pub trait Joints {
    /// The joint's free motion, if it has one.
    fn motion(&self, joint: JointId) -> Option<JointMotion>;
    /// Where it keeps the joint's rate.
    fn rates(&self, joint: JointId) -> PortRates;
}

impl Joints for World {
    fn motion(&self, joint: JointId) -> Option<JointMotion> {
        self.joint_motion(joint)
    }

    fn rates(&self, joint: JointId) -> PortRates {
        self.moved_by_ends(joint).map_or(PortRates::AtEnds, PortRates::Between)
    }
}

/// A port's joint and where it was at the start of the step.
#[derive(Clone, Copy, Debug)]
pub struct Port {
    /// The joint.
    pub joint: JointId,
    at: f64,
}

/// A drive line on a joint, summed over every port on it: (effort at zero rate, fall per unit rate).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// The joint.
    pub joint: JointId,
    /// Rotary (a hinge) or linear (a slider).
    pub rotary: bool,
    /// The effort at zero rate.
    pub effort: f64,
    /// The fall in effort per unit of rate.
    pub damping: f64,
}

impl Port {
    /// A port on `joint`.
    pub const fn new(joint: JointId) -> Self {
        Self { joint, at: 0.0 }
    }

    /// The joint's motion as a port's.
    fn motion<W: Joints + ?Sized>(world: &W, joint: JointId) -> Option<(PortMotion, f64)> {
        Some(match world.motion(joint)? {
            JointMotion::Turning { angle, rate } => (PortMotion::Turning { angle, rate }, angle.value()),
            JointMotion::Sliding { travel, rate } => (PortMotion::Sliding { travel, rate }, travel.value()),
        })
    }

    /// Before the solve: tells the network where the joint is and how fast it moves.
    pub fn sense<S: Scalar, T: Element<S>, W: Joints + ?Sized>(
        &mut self,
        world: &W,
        net: &mut Network<S>,
        h: Handle<T>,
    ) {
        if let Some((motion, at)) = Self::motion(world, self.joint) {
            self.at = at;
            net.set_motion(h, motion);
            net.set_rates(h, world.rates(self.joint));
        }
    }

    /// Before a solve that takes the step again from its start (a coupled step whose commit departed from its rows'
    /// line, `docs/decisions.md` §138): tells the network where the joint is, as [`Port::sense`] does, but with `rate`
    /// as its rate (the mean rate it moved at over the try undone, [`Port::mean_rate`]), so the step is linearised
    /// where that try ended.
    pub fn sense_at<S: Scalar, T: Element<S>, W: Joints + ?Sized>(
        &mut self,
        world: &W,
        net: &mut Network<S>,
        h: Handle<T>,
        rate: f64,
    ) {
        let Some((motion, at)) = Self::motion(world, self.joint) else { return };
        self.at = at;
        let motion = match motion {
            PortMotion::Turning { angle, .. } => PortMotion::Turning { angle, rate: RadiansPerSecond::new(rate) },
            PortMotion::Sliding { travel, .. } => PortMotion::Sliding { travel, rate: MetersPerSecond::new(rate) },
        };
        net.set_motion(h, motion);
    }

    /// After the world's step: the joint's mean rate over it, as [`Port::settle`] tells the network.
    pub fn mean_rate<W: Joints + ?Sized>(&self, world: &W, dt: f64) -> Option<f64> {
        Self::motion(world, self.joint).map(|(_, at)| (at - self.at) / dt)
    }

    /// After the solve: the port's drive line, added to `lines`.
    pub fn drive<S: Scalar, T: Element<S>>(&self, net: &Network<S>, h: Handle<T>, lines: &mut Vec<Line>) {
        let (rotary, effort, damping) = match net.drive(h) {
            Some(PortDrive::Torque { torque, damping }) => (true, torque.value(), damping.value()),
            Some(PortDrive::Force { force, damping }) => (false, force.value(), damping.value()),
            None => return,
        };
        add(lines, Line { joint: self.joint, rotary, effort, damping });
    }

    /// After the world's step: tells the network the joint's new position and its mean rate over the step.
    pub fn settle<S: Scalar, T: Element<S>, W: Joints + ?Sized>(
        &self,
        world: &W,
        net: &mut Network<S>,
        h: Handle<T>,
        dt: f64,
    ) {
        let Some((motion, at)) = Self::motion(world, self.joint) else { return };
        let mean = (at - self.at) / dt;
        let motion = match motion {
            PortMotion::Turning { .. } => {
                PortMotion::Turning { angle: Radians::new(at), rate: RadiansPerSecond::new(mean) }
            }
            PortMotion::Sliding { .. } => {
                PortMotion::Sliding { travel: Meters::new(at), rate: MetersPerSecond::new(mean) }
            }
        };
        net.set_motion(h, motion);
    }
}

/// Adds a drive line to its joint's in `lines`, or as that joint's first.
pub fn add(lines: &mut Vec<Line>, line: Line) {
    match lines.iter_mut().find(|l| l.joint == line.joint) {
        Some(l) => {
            l.effort += line.effort;
            l.damping += line.damping;
        }
        None => lines.push(line),
    }
}

/// Puts each summed line on its joint.
pub fn apply(world: &mut World, lines: &[Line]) {
    for l in lines {
        let drive = if l.rotary {
            Drive::Torque { torque: NewtonMeters::new(l.effort), damping: NewtonMeterSecondsPerRadian::new(l.damping) }
        } else {
            Drive::Force { force: Newtons::new(l.effort), damping: NewtonSecondsPerMeter::new(l.damping) }
        };
        world.set_joint_drive(l.joint, drive);
    }
}
