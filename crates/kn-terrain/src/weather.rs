//! The 1 Hz weather tick (`terrain.md` §3.6).

mod ground;
mod heave;
mod paved;
mod tick;

pub use tick::{Front, Shade, Shades, Weather};
pub(crate) use tick::{nanometres, surface_kind, weather_over, weather_tick};
