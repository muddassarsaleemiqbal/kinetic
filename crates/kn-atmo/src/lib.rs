//! The atmosphere (`docs/design/air-water-atmosphere.md`; plan 1.20): the air's state and motion at a world point.
//!
//! The crate is the air's physics alone: no world, no bodies, no terrain (`airwater` group, rank 10). A caller gives a
//! point, its height above the ground and what it knows of the weather, and gets the air's temperature, pressure,
//! density, viscosity and speed of sound, and the wind there.
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game. The §7.1
//! validation cases are tests beside the models they check.

pub mod isa;
pub mod moist;
pub mod sample;
pub mod transport;
pub mod turbulence;
pub mod wake;
pub mod wind;

pub use isa::{Inversion, Isa, SurfaceWeather, density_altitude, geopotential, standard};
pub use moist::{MoistAir, dew_point, moist_air, saturation_pressure};
pub use sample::{Air, AtmoQuery, AtmoSample, Cloud, CloudDeck, sample_atmo};
pub use transport::{dynamic_viscosity, speed_of_sound};
