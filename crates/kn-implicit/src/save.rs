//! Full-state save and restore of the machine solver (plan 1.06): a solver written to bytes and read back is the same
//! solver, bit for bit, and steps on exactly as the one it was saved from.
//!
//! Everything it carries is written through `serde` in `kn-save`'s binary form, its factor and scratch included,
//! except two things: its pieces' colliders, made again from the pieces on load as the solver made them when it was
//! built, and the narrow phase's manifold buffer, which every use clears first.

use crate::Solver;

impl Solver {
    /// The solver as bytes.
    ///
    /// # Errors
    ///
    /// If a part of it cannot be written ([`kn_save::Error`]).
    pub fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        kn_save::to_bytes(self)
    }

    /// A solver read back from [`Solver::save`]'s bytes.
    ///
    /// # Errors
    ///
    /// If `bytes` is not a whole save of this version ([`kn_save::Error`]).
    pub fn restore(bytes: &[u8]) -> Result<Self, kn_save::Error> {
        let mut solver: Self = kn_save::from_bytes(bytes)?;
        solver.pairs.rebuild_colliders(&solver.bodies);
        Ok(solver)
    }
}
