//! The synoptic driver (`weather-synoptic.md` §2.2, §5.1): lows and highs born well west of the map, steered east,
//! deepening and filling, with fronts on the deep lows.

pub mod births;
pub mod fronts;
pub mod state;
pub mod system;

pub use fronts::FrontWeights;
pub use state::{Fnv, MAX_SYSTEMS, STEP, Settings, SynopticDriver};
pub use system::{Placed, PressureSystem};

#[cfg(test)]
mod tests;
