//! Shafts between shafts (`machines-drivetrain.md` §5.1): torsional compliance with backlash, a
//! clutch disc's two-stage hub damper made of it, and Hooke's and constant-velocity joints as ratio rows between two leaf
//! hinges, never loop joints between bodies (§1.1); and what a shaft stands before it twists off or whirls.

mod hooke;
mod hub;
mod strength;
mod torsion;

pub use hooke::{CvJoint, HookeJoint};
pub use hub::{HubDamper, HubStage};
pub use strength::{ShaftTube, Whirl, Whirling};
pub use torsion::{Torsion, TorsionSpec};
