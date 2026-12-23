//! Gears and gearboxes (`machines-drivetrain.md` §4, §5.2): fixed stages and planetary sets as ratio couplings with
//! their mesh losses, and the stepped gearbox families whose engaged ratios are rows.

mod automatic;
mod compound;
mod cvt;
mod dct;
mod mesh;
mod planetary;
mod powershift;
mod solenoid;
mod split;
mod stage;
mod strength;
mod synchro;
mod tooth;

pub use automatic::{Automatic, AutomaticShafts, AutomaticSpec, Ratio};
pub use compound::{CompoundBox, CompoundSpec};
pub use cvt::{Cvt, CvtSpec};
pub use dct::{Dct, DctSpec};
pub use mesh::MeshLoss;
pub use planetary::Planetary;
pub use powershift::{Powershift, PowershiftSpec};
pub use solenoid::Solenoid;
pub use split::PowerSplit;
pub use stage::{GearStage, Mesh};
pub use strength::{BoxStrength, GearTeeth};
pub use synchro::{Synchro, SynchroBox, SynchroSpec};
pub use tooth::{PITTED, Tooth};
