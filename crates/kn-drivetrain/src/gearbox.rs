//! Gears and gearboxes (`machines-drivetrain.md` §4, §5.2): fixed stages and planetary sets as ratio couplings with
//! their mesh losses, and the stepped gearbox families whose engaged ratios are rows.

mod mesh;
mod planetary;
mod stage;

pub use mesh::MeshLoss;
pub use planetary::Planetary;
pub use stage::{GearStage, Mesh};
