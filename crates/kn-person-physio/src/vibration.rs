//! Whole-body vibration on the seat (`person-physiology-camera.md` §1.3): ISO 2631-1's frequency weightings as
//! digital filters at the physics rate, and the running weighted acceleration the engineering view plots.
//!
//! - [`Biquad`]: one second-order section, transposed direct form II.
//! - [`Weighting`]: `W_k` (vertical) and `W_d` (horizontal) of ISO 2631-1:1997 Annex A as chains of biquads by the
//!   bilinear transform at 240 Hz, each section pre-warped at its own corner, with a high shelf restoring what the
//!   transform squeezes towards the Nyquist frequency (`docs/decisions.md` §463).
//! - [`RideMeter`]: the three axes weighted on the seat and their running RMS over 10 s.

mod biquad;
mod meter;
mod weighting;

pub use biquad::Biquad;
pub use meter::{RideMeter, SeatAcceleration};
pub use weighting::{RATE, Weighting, WeightingFilter};

#[cfg(test)]
mod tests;
