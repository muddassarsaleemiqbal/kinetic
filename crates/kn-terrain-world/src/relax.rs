//! Repose relaxation (`terrain.md` §4.3): loose soil steeper than its angle of repose slides to its neighbours, by a
//! Jacobi pass that first plans every cell's outflow from one snapshot (read only, in parallel by block), then has
//! every block gather its whole ticks (writes disjoint, in parallel), so the result is exact in mass and the same on
//! any number of threads. After Musgrave, Kolb and Mace, "The synthesis and rendering of eroded fractal terrains",
//! SIGGRAPH 1989, and Sumner, O'Brien and Hodgins, *Computer Graphics Forum* 18(1):17–26, 1999.

mod gather;
mod plan;
mod share;
mod window;

#[cfg(test)]
mod tests;

pub use gather::relax_pass;
pub(crate) use kn_units::floor_u64;
pub use plan::{SETTLE, START_MARGIN};
pub(crate) use window::loose_units;
