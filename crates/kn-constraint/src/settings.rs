//! How the world is stepped: its gravity, its step and its substeps.

use kn_math::DVec3;
use kn_units::{MetersPerSecondSquared, Seconds};

/// How the world is stepped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    /// Gravitational acceleration, world (y is up), in m/s².
    pub gravity: DVec3,
    /// One step's length.
    pub step: Seconds,
    /// Substeps per step.
    pub substeps: usize,
    /// Whether a tree's light branches have joint blocks of their own, solved one after another, rather than every
    /// joint row of the tree in one exact block (`block/branch.rs`). On by default; off, the solve is the exact one
    /// the split is measured against.
    pub branch_blocks: bool,
}

impl Default for Settings {
    /// Standard gravity (9.806 65 m/s², ISO 80000-3), 60 steps a second, 4 substeps, light branches in blocks of
    /// their own.
    fn default() -> Self {
        Self {
            gravity: DVec3::new(0.0, -9.806_65, 0.0),
            step: Seconds::new(1.0 / 60.0),
            substeps: 4,
            branch_blocks: true,
        }
    }
}

impl Settings {
    /// The magnitude of gravity.
    #[must_use]
    pub fn g(&self) -> MetersPerSecondSquared {
        MetersPerSecondSquared::new(self.gravity.length())
    }

    /// A substep's length when the step is split into `substeps`.
    #[must_use]
    pub fn substep_length(&self, substeps: usize) -> Seconds {
        Seconds::new(self.step.value() / f64::from(u32::try_from(substeps.max(1)).unwrap_or(1)))
    }
}
