//! The weather's air (`docs/design/weather-synoptic.md`; plan 1.30).
//!
//! - [`wind`]: the geostrophic, gradient and 10 m wind from the pressure field (Holton & Hakim 2013; Stull 2017).
//! - [`moisture`]: the lifting condensation level (Bolton 1980), wet-bulb temperature (Stull 2011) and the moist
//!   adiabatic lapse rate.
//! - [`visibility`]: Koschmieder's range through clean air, rain, snow and fog.
//! - [`phase`]: what falls, from Bourgouin's areas and the wet-bulb temperature.
//! - [`orographic`]: rain forced up slopes and the föhn beyond (Smith & Barstad 2004), and the wind down the lee.
//! - [`breeze`]: the sea breeze by day and the land breeze by night (Simpson 1994).
//! - [`pool`]: the cold air and the fog that gather in valleys on clear still nights.
//! - [`climate`]: the career's short year and the coast's seasons.
//! - [`driver`]: the seeded lows, highs and fronts, stepped in exact 600 s sub-steps.
//! - [`grid`]: the weather at a place and over the map.
//! - [`forecast`]: the same for the next 72 h, as unsure as a real forecast.

pub mod breeze;
pub mod climate;
pub mod driver;
pub mod forecast;
pub mod grid;
pub mod moisture;
pub mod orographic;
pub mod phase;
pub mod pool;
pub mod tower;
pub mod visibility;
pub mod wind;

pub use climate::{Calendar, Climate};
pub use driver::{Settings, SynopticDriver};
pub use forecast::Forecast;
pub use grid::{Grid, Ground, Lie, Sample};
pub use orographic::{Inflow, Land, Orographic};
pub use phase::{Level, PrecipKind};
pub use wind::{Gradient, Wind};

#[cfg(test)]
mod tests;
