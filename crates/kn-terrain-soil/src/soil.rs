//! The soil kinds, their published parameters, and the published reference states the tests and the moisture
//! states anchor to.

mod kind;
mod params;
mod reference;

pub use kind::{RigidSurface, SoilKind};
pub use params::{Elastic, SoilParams};
pub use reference::{Reference, TABLE_2_3};
