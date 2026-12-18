//! Sun, sky and radiation (`docs/design/weather-radiation.md`; plan 1.30).
//!
//! - [`sun`]: the sun's position from the simulation clock and the place (Meeus 1998, ch. 25 and 28).
//! - [`moon`]: the moon's position, phase and light (the Astronomical Almanac's low-precision series; Krisciunas &
//!   Schaefer 1991).
//! - [`air`]: the sunlight above the air and the air mass it crosses (Spencer 1971; Kasten & Young 1989).
//! - [`clear`] and [`cloud`]: global, direct and diffuse sunlight under a clear sky (Ineichen & Perez 2002) and
//!   through three cloud layers (Stephens 1978; Kasten & Czeplak 1980).
//! - [`plane`]: the sunlight on a tilted surface (Hay–Davies–Klucher–Reindl; Duffie & Beckman 2013 §2.16).
//! - [`sky`]: the sky's longwave radiation (Brutsaert 1975; Crawford & Duchon 1999).
//! - [`moist`]: saturation vapour pressure, dew point and specific humidity (Alduchov & Eskridge 1996).
//! - [`surface`]: a surface's energy balance and the temperature it settles at.
//! - [`ground`]: soil, road and bridge columns under the weather, with dew, frost and ice on top.

pub mod air;
pub mod clear;
pub mod cloud;
pub mod ground;
pub mod moist;
pub mod moon;
pub mod plane;
pub mod sky;
pub mod sun;
pub mod surface;

pub use clear::Irradiance;
pub use cloud::CloudLayer;
pub use ground::{Column, Surroundings, Wetness};
pub use moon::Moon;
pub use plane::Plane;
pub use sun::{Place, Sun};
pub use surface::Exposure;

#[cfg(test)]
mod tests;
