//! The packed solver: contacts between lone bodies (single free bodies, most of a pile of boxes), and between a
//! lone body and a static or sleeping one, solved on packed arrays in parallel.
//!
//! The general solver handles any row on any tree, one row at a time, through each tree's articulated quantities;
//! for a box on a box that is many times the work the physics needs, and a pile of ten thousand boxes took 110 ms
//! a step. Here each lone body is a velocity, a displacement, an inverse mass and an inverse inertia in packed
//! arrays; each contact constraint holds up to four points with their anchors and effective masses; and the
//! constraints are coloured so that no colour has two on one body, which lets a colour's constraints be solved at
//! once on the thread pool with results that do not depend on the number of threads (Catto, "Solver2D", 2024;
//! Box2D v3's graph colouring and solver stages). A colour's constraints are solved four at a time in wide lanes
//! (`bundle.rs`, `wide.rs`), and a step that has no general rows runs all its substeps in one broadcast. The rows are the general solver's soft contact
//! (`solve.rs`); where the general solver projects positions after the push (`project.rs`), to take
//! out the free motion's drift beyond `h v`, the packed one folds that drift into the biased row, which is exact
//! for it and saves three passes (`solve.rs`).
//!
//! A lone body that a general row also touches (a box against an arm of a vehicle) stays packed: its velocity and
//! pose are handed to its tree around the general solver's passes and taken back after.

mod bundle;
mod constraint;
mod multirate;
mod order;
mod ropes;
mod single;
mod solve;
mod stages;
mod state;
mod substep;
mod wide;

pub use multirate::FastSet;
pub use single::{HERTZ, RATE};
pub(crate) use substep::Hand;
pub use substep::Lone;

/// No packed body: a still or static side, or a tree the packed solver does not take.
pub const STILL: u32 = u32::MAX;

/// Whether packed body `i` is held by anything, so that its spin is to be kept from reading more than it holds
/// (`BodyMass::integrate`): a packed constraint (its `first`), or a rope or a general row ([`Lone::tethered`]). One in flight
/// turns by Euler's equations, whatever else its world has in it.
fn is_held(i: usize, first: &[u32], tethered: &[bool]) -> bool {
    first.get(i).is_some_and(|&slot| slot != STILL) || tethered.get(i).copied().unwrap_or(false)
}
