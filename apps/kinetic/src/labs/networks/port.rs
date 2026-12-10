//! The glue between a network's mechanical port and a joint of the multibody world (`docs/decisions.md`, entry 4).
//!
//! Each step: the port is told where the joint is and how fast it moves; the network solves; its drive line
//! (an effort that falls straight with the rate) goes to the joint, which the multibody solver applies
//! implicitly; after the world steps, the port is told the joint's new position and its mean rate over the step,
//! and the network commits.

use kn_net::{Element, Handle, Network, PortDrive, PortMotion, Scalar};
use kn_physics::{Drive, JointId, JointMotion, World};
use kn_units::{Meters, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons};
use kn_units::{Radians, RadiansPerSecond};

/// A port's joint and where it was at the start of the step.
#[derive(Clone, Copy, Debug)]
pub(super) struct Port {
    /// The joint.
    pub(super) joint: JointId,
    at: f64,
}

/// A drive line on a joint, summed over every port on it: (effort at zero rate, fall per unit rate).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Line {
    /// The joint.
    pub(super) joint: JointId,
    /// Rotary (a hinge) or linear (a slider).
    pub(super) rotary: bool,
    /// The effort at zero rate.
    pub(super) effort: f64,
    /// The fall in effort per unit of rate.
    pub(super) damping: f64,
}

impl Port {
    /// A port on `joint`.
    pub(super) const fn new(joint: JointId) -> Self {
        Self { joint, at: 0.0 }
    }

    /// The joint's motion as a port's.
    fn motion(world: &World, joint: JointId) -> Option<(PortMotion, f64)> {
        Some(match world.joint_motion(joint)? {
            JointMotion::Turning { angle, rate } => (PortMotion::Turning { angle, rate }, angle.value()),
            JointMotion::Sliding { travel, rate } => (PortMotion::Sliding { travel, rate }, travel.value()),
        })
    }

    /// Before the solve: tells the network where the joint is and how fast it moves.
    pub(super) fn sense<S: Scalar, T: Element<S>>(&mut self, world: &World, net: &mut Network<S>, h: Handle<T>) {
        if let Some((motion, at)) = Self::motion(world, self.joint) {
            self.at = at;
            net.set_motion(h, motion);
        }
    }

    /// After the solve: the port's drive line, added to `lines`.
    pub(super) fn drive<S: Scalar, T: Element<S>>(&self, net: &Network<S>, h: Handle<T>, lines: &mut Vec<Line>) {
        let (rotary, effort, damping) = match net.drive(h) {
            Some(PortDrive::Torque { torque, damping }) => (true, torque.value(), damping.value()),
            Some(PortDrive::Force { force, damping }) => (false, force.value(), damping.value()),
            None => return,
        };
        add(lines, Line { joint: self.joint, rotary, effort, damping });
    }

    /// After the world's step: tells the network the joint's new position and its mean rate over the step.
    pub(super) fn settle<S: Scalar, T: Element<S>>(&self, world: &World, net: &mut Network<S>, h: Handle<T>, dt: f64) {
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

/// Adds a drive line to the joint's sum.
fn add(lines: &mut Vec<Line>, line: Line) {
    match lines.iter_mut().find(|l| l.joint == line.joint) {
        Some(l) => {
            l.effort += line.effort;
            l.damping += line.damping;
        }
        None => lines.push(line),
    }
}

/// Puts each summed line on its joint.
pub(super) fn apply(world: &mut World, lines: &[Line]) {
    for l in lines {
        let drive = if l.rotary {
            Drive::Torque { torque: NewtonMeters::new(l.effort), damping: NewtonMeterSecondsPerRadian::new(l.damping) }
        } else {
            Drive::Force { force: Newtons::new(l.effort), damping: NewtonSecondsPerMeter::new(l.damping) }
        };
        world.set_joint_drive(l.joint, drive);
    }
}
