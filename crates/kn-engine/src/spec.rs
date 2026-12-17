//! An engine's specification (`machines-engines.md` §2.1; `docs/catalogue/engines.md`): its geometry within the
//! catalogue's real limits, its layout and firing phases, its fuel, and the parameters of its parts.
//!
//! An engine is never a fixed size: every number here is a parameter, checked against the catalogue's limits when the
//! engine is built. The firing phases come from the layout and a real firing order where one is standard.

mod fuel;
mod geometry;
mod layout;
#[cfg(test)]
mod tests;

pub use fuel::{Fuel, Ignition};
pub use geometry::{Cycle, Geometry, SpecError};
pub use layout::{Cylinder, Layout, cylinders};
