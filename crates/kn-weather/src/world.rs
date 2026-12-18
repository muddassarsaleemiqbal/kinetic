//! The world's weather: its cadence and the light at a place.

pub mod light;
pub mod state;

pub use light::{Light, light, sky_clock};
pub use state::{Globe, WeatherWorld};
