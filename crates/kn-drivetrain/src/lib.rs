//! Mechanical power transmission (`docs/design/machines-drivetrain.md`; plan 1.17): clutches, torque converters,
//! stepped gearboxes, CVT and power split, compliant shafts and U-joints, differentials, transfer cases, PTOs,
//! retarders, parking pawls and electric screw jacks.
//!
//! The crate is the drivetrain's physics alone (`machines` group, rank 12): no world, no bodies and no solver. A
//! [`Driveline`] holds shafts, each one hinge in the multibody solver, and the rows and ratio couplings its parts ask
//! that solver to hold between them; each step its parts set their rows and torques from the shafts' motion, and
//! read back what was solved. Putting a driveline to a world is `kn-couple-machines`'s.
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game.

pub mod bath;
pub mod belt;
pub mod cable;
pub mod chain;
pub mod clutch;
pub mod converter;
pub mod differential;
pub mod gearbox;
pub mod leg;
pub mod line;
pub mod pawl;
pub mod pto;
pub mod retarder;
pub mod screw;
pub mod shaft;
pub mod transfer;
pub mod variator;
pub mod worm;

pub use line::{
    Coupling, CouplingId, Driveline, Handle, Motion, Part, Plan, RIGID, Row, RowId, RowKind, Shaft, ShaftDrive, Solved,
};
