//! The weather's front door (`docs/design/weather.md` §8.1; plan 1.30): one world's weather stepped in its phases,
//! the air and the light at a place, a snapshot for drawing and sound, and save and restore.
//!
//! - [`ground`]: the water, ice and snow on the ground (phase C).
//! - [`world`]: [`WeatherWorld`], its cadence, and the light at a place.
//! - [`snapshot`]: what drawing and sound read each frame.
//! - [`save`]: the saved state and its restore.

pub mod ground;
pub mod save;
pub mod snapshot;
pub mod world;

pub use save::Saved;
pub use snapshot::Snapshot;
pub use world::{Burst, Deck, Globe, Hailfall, Light, WeatherWorld};

#[cfg(test)]
mod tests;
