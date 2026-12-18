//! Fatigue of built members (plan 1.26; `damage-wear-structure.md` §5).
//!
//! - [`sn`]: EN 1993-1-9 and EN 1999-1-3 S–N curves with their cut-offs, and the mean-stress corrections.
//! - [`rainflow`]: the streaming four-point rainflow count of ASTM E1049, in fixed memory.
//! - [`hotspot`]: a hot-spot's Palmgren–Miner sum, its duty rate and the closed-form time skip.
//! - [`crack`]: the visible crack from D = 0.75 and what it takes from the section.

pub mod crack;
pub mod hotspot;
pub mod rainflow;
pub mod sn;

pub use crack::Stage;
pub use hotspot::{HotSpot, Segment, Skip};
pub use rainflow::{Cycle, Rainflow};
pub use sn::{Curve, Detail, Mean};
