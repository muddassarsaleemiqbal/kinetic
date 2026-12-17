//! The open sea's surface (`air-water-hydro.md` §1, plan 1.20).
//!
//! - [`spectrum`]: the JONSWAP and Pierson–Moskowitz wave spectra and the cos-2s directional spreading.
//! - [`dispersion`]: linear (Airy) dispersion at any depth, both ways.
//! - [`ocean`]: the deterministic two-band FFT ocean, its amplitudes drawn from a counter noise so the simulation
//!   and the renderer derive the same waves from the same seed, advanced by the simulation's own time.
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game.

pub mod dispersion;
pub mod ocean;
pub mod spectrum;

pub use dispersion::{frequency, group_speed, wavenumber};
pub use ocean::{Band, Ocean};
pub use spectrum::{SeaState, pierson_moskowitz, pierson_moskowitz_peak, spreading};
