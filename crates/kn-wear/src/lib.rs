//! Wear of built parts from the work they do (plan 1.28; `damage-wear-wear-faults.md` §2).
//!
//! - [`brake`]: brake pads by Archard's law, faster and slipperier past their fade onset.
//! - [`bearing`]: rolling bearings by ISO 281's modified rating life, consumed revolution by revolution.
//! - [`bush`]: plain pins and bushes by Archard's pressure-times-sliding law, their clearance growing.
//! - [`edge`]: cutting edges and teeth by Rabinowicz's abrasion, their tips rounding.
//! - [`insulation`]: winding and cable insulation by IEC 60085's Arrhenius ageing.

pub mod bearing;
pub mod brake;
pub mod bush;
pub mod edge;
pub mod insulation;

pub use bearing::{Bearing, BearingStage};
pub use brake::Pad;
pub use bush::Bush;
pub use edge::Edge;
pub use insulation::Insulation;

#[cfg(test)]
mod tests;
