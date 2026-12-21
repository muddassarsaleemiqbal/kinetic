//! A vehicle's shape and hull compiled for the far tiers (`lod-systems.md` §2.2): the air's force and moment over
//! the directions the wind can come from, and the hull's hydrostatics over its drafts, each swept from the vehicle's
//! own panels and shell at load time and read here by interpolation.

mod aero;
mod hull;

pub use aero::AeroPolar;
pub use hull::{Afloat, HullSlice, HullTable};
