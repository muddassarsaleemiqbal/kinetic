//! Shafts between shafts (`machines-drivetrain.md` §5.1): torsional compliance with backlash, a
//! clutch disc's two-stage hub damper made of it, and Hooke's and constant-velocity joints as ratio rows between two leaf
//! hinges, never loop joints between bodies (§1.1).

mod hooke;
mod hub;
mod torsion;

pub use hooke::{CvJoint, HookeJoint};
pub use hub::{HubDamper, HubStage};
pub use torsion::{Torsion, TorsionSpec};
