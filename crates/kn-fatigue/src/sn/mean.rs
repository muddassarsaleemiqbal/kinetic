//! Mean-stress corrections: the stress range a cycle counts as on its detail's S–N curve.

use kn_math::det;
use kn_units::Pascals;

use super::Curve;

/// How a detail's mean stress changes the range it counts.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Mean {
    /// An as-welded joint: tensile residual stress near yield makes every cycle count at its full range, whatever
    /// its mean (EN 1993-1-9 §7.2.1(1)).
    Welded,
    /// Unwelded or stress-relieved welded steel: the compressive part of a range counts at 60 % (EN 1993-1-9
    /// §7.2.1(2)).
    Relieved,
    /// Unwelded shafts, bolts, springs and base members: the modified Goodman line (Budynas & Nisbett, *Shigley's
    /// Mechanical Engineering Design*, ch. 6), Δσ_eff = Δσ / max(0.1, 1 − max(0, σ_m) / f_u). A compressive mean
    /// counts as zero, so compression never lengthens a life without bound.
    Goodman {
        /// The ultimate tensile strength, f_u.
        ultimate: Pascals,
    },
}

/// The share of a compressive range that a relieved detail counts.
const COMPRESSIVE_SHARE: f64 = 0.6;

/// The least Goodman factor: a mean at or past the ultimate counts ten times its range, not infinitely.
const LEAST_GOODMAN: f64 = 0.1;

impl Mean {
    /// The range this cycle counts at, from its range and mean.
    #[must_use]
    pub fn effective(self, range: Pascals, mean: Pascals) -> Pascals {
        match self {
            Self::Welded => range,
            Self::Relieved => {
                let high = mean.value() + 0.5 * range.value();
                let low = mean.value() - 0.5 * range.value();
                let tension = det::max(high, 0.0) - det::max(low, 0.0);
                let compression = det::min(high, 0.0) - det::min(low, 0.0);
                Pascals::new(tension + COMPRESSIVE_SHARE * compression)
            }
            Self::Goodman { ultimate } => {
                let factor = 1.0 - det::max(mean.value(), 0.0) / ultimate.value();
                range / det::max(LEAST_GOODMAN, factor)
            }
        }
    }
}

/// A fatigue hot-spot's detail: its S–N curve and how its mean stress counts.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Detail {
    /// The S–N curve.
    pub curve: Curve,
    /// The mean-stress correction.
    pub mean: Mean,
}

impl Detail {
    /// An as-welded steel detail of this category.
    #[must_use]
    pub const fn welded(category: Pascals) -> Self {
        Self { curve: Curve::steel(category), mean: Mean::Welded }
    }

    /// The Palmgren–Miner damage of one cycle of this range about this mean.
    #[must_use]
    pub fn damage(&self, range: Pascals, mean: Pascals) -> f64 {
        self.curve.damage(self.mean.effective(range, mean))
    }
}
