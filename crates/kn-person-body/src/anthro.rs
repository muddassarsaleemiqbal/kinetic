//! Anthropometry: how big each segment is and how its mass is spread, from a stature and a mass.
//!
//! de Leva, "Adjustments to Zatsiorsky–Seluyanov's segment inertia parameters", *J. Biomechanics* 29(9), 1996,
//! Table 4 (male), cross-checked against Winter, *Biomechanics and Motor Control of Human Movement*, 4th ed., 2009,
//! Table 4.1. The trunk is split as de Leva splits it: the lower trunk is the pelvis segment, the middle and upper
//! trunk together the torso. Builds span ISO 7250-1's and ANSUR II's 5th to 95th percentiles.

mod build;
mod table;

pub use build::{Build, BuildError};
pub use table::{Row, row};

#[cfg(test)]
mod tests;
