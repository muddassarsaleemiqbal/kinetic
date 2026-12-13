//! Physics plan P1: scenes stepped as whole-frame island tasks ([`crate::archipelago`]) beside today's one stage, in
//! one run on one machine. Each machine or rig starts with a world and network of its own and runs all of a frame's
//! steps in one task on the pool, so no step waits on the others at a world-wide barrier; parts that may meet are
//! joined first. A hash of each part's bodies and network lets the two be compared bit for bit.

pub mod fleet;
pub mod pickups;
mod run;

pub use fleet::SPACING;
pub use run::Report;
