//! Free-surface water (`air-water-hydro.md` §1 and §2, plan 1.20).
//!
//! - [`spectrum`]: the JONSWAP and Pierson–Moskowitz wave spectra and the cos-2s directional spreading.
//! - [`swell`]: a far storm's waves as they come in, the long ones first.
//! - [`dispersion`]: linear (Airy) dispersion at any depth, both ways.
//! - [`ocean`]: the deterministic two-band FFT ocean, its amplitudes drawn from a counter noise so the simulation
//!   and the renderer derive the same waves from the same seed, advanced by the simulation's own time, with the
//!   surface's motion from linear wave theory.
//! - [`water`]: one query for the water at a point: lakes, rivers by Manning's equation, the sea with its tide and
//!   current, and the terrain's puddles.
//! - [`aquifer`]: the ground water under a worked site, its table and what of it fills a pit.
//! - [`runoff`]: rain water running over worked ground at run time, and the soil it cuts and lays down.
//! - [`scour`]: the hole a river digs round a bridge's pier, and [`riprap`]: the stone laid round it to stop that.
//!
//! Every model cites its published source in its module's doc comment; nothing is taken from any game.

pub mod aquifer;
pub mod dispersion;
pub mod ocean;
pub mod riprap;
pub mod runoff;
pub mod scour;
pub mod spectrum;
pub mod swell;
pub mod water;

pub use aquifer::{Aquifer, Layer, Over};
pub use dispersion::{frequency, group_speed, wavenumber};
pub use ocean::{Band, Bed, Fan, Frame, Mean, Ocean, OceanFrame, Reader, Surface, Wave};
pub use riprap::Apron;
pub use scour::{Hole, Nose, Pier, Raft, Stream};
pub use spectrum::{SeaState, pierson_moskowitz, pierson_moskowitz_peak, spreading};
pub use swell::Swell;
pub use water::{
    Coast, Lake, Plain, Reach, Station, Tide, Water, WaterKind, WaterQuery, WaterSample, manning, sample_water,
};
