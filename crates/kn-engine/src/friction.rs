//! Mechanical losses and lubrication (`machines-engines.md` §3.3 and §5): Chen–Flynn friction with the oil's own
//! viscosity, the internal oil pump's gallery pressure, and the main bearings' heat when the oil fails.

mod bearings;
mod chen_flynn;
mod oil;
#[cfg(test)]
mod tests;

pub use bearings::{Bearings, STARVED};
pub use chen_flynn::ChenFlynn;
pub use oil::{OilGrade, OilPump, WARM};
