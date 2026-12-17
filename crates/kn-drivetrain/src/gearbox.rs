//! Gears and gearboxes (`machines-drivetrain.md` §4, §5.2): fixed stages and planetary sets as ratio couplings with
//! their mesh losses, and the stepped gearbox families whose engaged ratios are rows.

mod compound;
mod cvt;
mod mesh;
mod planetary;
mod powershift;
mod split;
mod stage;

pub use compound::{CompoundBox, CompoundSpec};
pub use cvt::{Cvt, CvtSpec};
pub use mesh::MeshLoss;
pub use planetary::Planetary;
pub use powershift::{Powershift, PowershiftSpec};
pub use split::PowerSplit;
pub use stage::{GearStage, Mesh};
