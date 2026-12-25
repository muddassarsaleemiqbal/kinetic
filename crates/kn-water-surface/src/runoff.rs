//! Run-time surface water over worked ground, and the soil it cuts and lays down (`air-water-hydro.md` §2.4,
//! `terrain.md` §3.8): rain gathering in ruts and trenches, creeks cut through dug ground, pits that fill and spill.
//!
//! A [`Runoff`] is a rectangle of the terrain's own 0.125 m cells. It knows nothing of the terrain: each tick its caller
//! hands it every cell's ground height and top soil ([`Ground`]), and takes back what the water lifted and laid
//! ([`Moved`]). Water is held in whole nanometres of depth and soil in the caller's whole ticks, so both ledgers close to
//! the unit whatever the flow does.
//!
//! The water runs by the shallow-water equations, sub- and supercritical alike (`flow.rs`, `faces.rs`), and cuts, carries
//! and lets down soil by WEPP's rill detachment, transport capacity and settling (`soil.rs`).
//!
//! A step goes over the cells water runs on (`sheet.rs`) four at a time, in bands of rows side by side on every thread
//! (`band.rs`). Every number is the one the cells would give one by one, so neither the bands nor the threads show.

mod band;
mod faces;
mod flow;
mod pond;
mod pour;
mod push;
mod reach;
mod ring;
mod scour;
mod sheet;
mod soil;
mod step;
mod wide;
mod window;

pub use soil::{Erodible, KINDS, Moved, fall_speed};
pub use window::{Edge, Edges, FILM, Ground, Left, OPEN, Runoff, RunoffSaved, TICK_RATE, Top, WALLS};

#[cfg(test)]
mod tests;
