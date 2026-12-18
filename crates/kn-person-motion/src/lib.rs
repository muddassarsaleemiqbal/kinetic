//! The person's motion (`docs/design/person-motion-interaction.md` §1, §2.1; plan 1.34): where the limbs go and how
//! the feet are placed, as laws on plain numbers.
//!
//! - [`limb`]: the seven-joint limb's inverse kinematics in closed form by its swivel angle (Tolani, Goswami & Badler
//!   2000), for the arms onto controls and the legs onto the ground, inside every joint's range of motion.
//! - [`gait`]: a parametric walking gait (the design's motion-matched clips come later, `docs/decisions.md` §415):
//!   step length and cadence from the speed, the next footfall over stairs, steps and slopes within the step-height
//!   envelope, and the swing foot's clearing path.
//! - [`foot`]: the sole laid on the ground within the ankle's range, and the pelvis lowered for the lower foot.
//! - [`blend`]: inertialised blends of a reference that jumps (Bollo 2018).
//!
//! The crate is on the foundation and the body alone (`person` group, rank 12): no world and no solver.
//! `kn-couple-person` reads the bodies' state into it and drives the joints to what it asks for. Vectors are
//! `kn-math`'s `DVec3` in SI units, y up, the body facing +x with its right side towards +z.

pub mod blend;
pub mod foot;
pub mod gait;
pub mod limb;

pub use gait::{Cadence, Envelope, Footfall, Sole, Step, SwingPath};
pub use limb::{Angles, Hinge, Limb, LimbPose, Refusal, Target};
