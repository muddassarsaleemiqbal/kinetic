//! The deterministic work-unit budget (`lod.md` §3.3; `decisions.md` §27): one work unit is a P-core microsecond of
//! work, priced by a calibrated cost model, never measured time, so the tiers chosen are the same on any machine.

use core::ops::{Add, AddAssign, Sub};

/// A count of work units.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct WorkUnits(pub u64);

impl Add for WorkUnits {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self(self.0.saturating_add(other.0))
    }
}

impl AddAssign for WorkUnits {
    fn add_assign(&mut self, other: Self) {
        *self = *self + other;
    }
}

impl Sub for WorkUnits {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self(self.0.saturating_sub(other.0))
    }
}

/// The simulation's budget a frame on the base M4: the 8 ms frame times its 4.0 P-units.
pub const SIM_BUDGET_WU: WorkUnits = WorkUnits(32_000);
/// The worst frame's cap on the base M4.
pub const WORST_FRAME_WU: WorkUnits = WorkUnits(48_000);
/// Normal promotions a frame through the transition queue: 1.2 ms of wall at 4.0 P-units.
pub const MAX_TRANSITION_WU: WorkUnits = WorkUnits(4_800);
/// Promotions fill the budget only to this share, in hundredths, leaving room for a wake.
pub const PROMOTION_FILL: u64 = 90;

/// An entity's cost a frame at each tier, in work units, finest first (`SimLod::index`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TierCosts(pub [WorkUnits; 5]);

impl TierCosts {
    /// The cost at `tier`.
    #[must_use]
    pub fn at(&self, tier: crate::SimLod) -> WorkUnits {
        self.0.get(tier.index()).copied().unwrap_or_default()
    }
}
