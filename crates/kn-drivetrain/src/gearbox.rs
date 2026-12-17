//! Gears and gearboxes (`machines-drivetrain.md` §4, §5.2): fixed stages and planetary sets as ratio couplings with
//! their mesh losses, and the stepped gearbox families whose engaged ratios are rows.

mod compound;
mod mesh;
mod planetary;
mod powershift;
mod stage;

pub use compound::{CompoundBox, CompoundSpec};
pub use mesh::MeshLoss;
pub use planetary::Planetary;
pub use powershift::{Powershift, PowershiftSpec};
pub use stage::{GearStage, Mesh};
