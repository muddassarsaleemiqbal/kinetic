//! Tools in soil (`terrain.md` §4; plan 1.09): Reece's fundamental earthmoving equation over McKyes's planar wedge
//! and McKyes–Ali's side crescents, with Swick–Perumpral's speed term and a fixed-cost search for the failure plane;
//! a bucket's ISO 7451 struck and heaped capacity; Beverloo's granular discharge; the swept-volume cut.

mod bucket;
mod cutting;
mod discharge;
mod sweep;

pub use bucket::{heap_volume, heaped_volume};
pub use cutting::{Cut, CutFactors, MAX_RAKE, Tool, cut, cut_factors};
pub use discharge::{BEVERLOO_C, BEVERLOO_K, circular_discharge, slot_discharge};
pub use sweep::{CellIndex, Stroke};
