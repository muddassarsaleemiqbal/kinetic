//! A seven-joint limb's inverse kinematics in closed form, by its swivel angle (Tolani, Goswami & Badler,
//! "Real-time inverse kinematics techniques for anthropomorphic limbs", *Graphical Models* 62(5), 2000).
//!
//! An arm (shoulder ball, elbow hinge, wrist ball) and a leg (hip ball, knee hinge, ankle ball) are the same chain:
//! a root ball, a middle hinge and an end ball, seven degrees of freedom. Given where the tip must be and how the end
//! segment must be turned, the end joint's place follows; the middle hinge's bend follows from the root–end distance
//! by the law of cosines; the middle joint then lies on a circle about the root–end line, and the one angle left,
//! the swivel `ψ` round that circle, is chosen to keep every joint inside its range of motion, starting from a
//! comfortable reference (the elbow down and out, the knee forward). The root's and end's rotations follow exactly.
//!
//! - [`Limb`]: the chain's lengths, hinge, ranges and comfortable pole, from a body's [`Layout`].
//! - [`Angles`]: a ball joint's rotation as flexion, abduction and twist, the convention its range is checked in.
//! - [`Limb::solve`] and [`Limb::forward`]: the inverse and the forward kinematics.
//!
//! Everything is in the limb's frame: its origin at the root joint, x forward, y up, z to the body's right, the limb
//! hanging straight down at rest. A left limb is solved as the right one mirrored across the body's mid-plane.
//!
//! [`Layout`]: kn_person_body::Layout

mod angles;
mod chain;
mod solve;

pub use angles::Angles;
pub use chain::{Hinge, Limb};
pub use solve::{LimbPose, Refusal, Target, mirror_point, mirror_rotation};

#[cfg(test)]
mod tests;
