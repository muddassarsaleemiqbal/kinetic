//! Ground, road and bridge surfaces (`weather-radiation.md` §3.2 and §3.4): a column of layers stepped by backward
//! Euler, its skin in the sun, the sky and the air, and the dew, frost and ice on top.
//!
//! - [`column`]: the layers, the skin's heat balance and the one tridiagonal solve a step.
//! - [`kinds`]: the soil, road and bridge columns every weather cell keeps.
//! - [`wet`]: dew and hoarfrost from the air, the film's freezing and melting.

pub mod column;
pub mod kinds;
pub mod wet;

pub use column::{Base, Column, Layer, Skin, Surroundings, convection};
pub use wet::Wetness;

#[cfg(test)]
mod tests;
