//! The air's coupling to the world (`docs/design/air-water-aero.md` §5.2 and §6.1; plan 1.21): what `kn-aero-surface`
//! and `kn-aero-duct` work out, put on bodies and into the heat networks.
//!
//! - [`body`]: a body's built shape and wings in the air, their wrench applied each step, the symmetric positive part
//!   of its velocity Jacobian handed to the physics as implicit damping and the rest left explicit.
//! - [`split`]: that split, a 6 × 6 symmetric eigendecomposition by Jacobi rotations.
//! - [`cooling`]: a cooling path's air fed through its stacked radiator cores in the heat network.

pub mod body;
pub mod cooling;
pub mod split;

pub use body::{AeroBody, Medium, Mounted};
pub use cooling::CoolingPath;
pub use split::Split;
