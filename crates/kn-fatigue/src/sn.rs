//! S–N (Wöhler) curves: the cycles a detail survives at a constant stress range.
//!
//! The steel curves are EN 1993-1-9:2005 §7.1: a detail category Δσ_C is the stress range at 2 × 10⁶ cycles, the
//! slope is m₁ = 3 down to the constant-amplitude fatigue limit Δσ_D at 5 × 10⁶ cycles, then m₂ = 5 down to the
//! cut-off limit Δσ_L at 10⁸ cycles, below which a range does no damage. Shear ranges keep m = 5 from Δτ_C to the
//! cut-off at 10⁸. Aluminium (EN 1999-1-3:2007) has the same shape with the detail's own m₁ and m₂ = m₁ + 2.

mod mean;

pub use mean::{Detail, Mean};

use kn_math::det;
use kn_units::Pascals;

/// The cycles at which a detail category is quoted.
const CATEGORY_CYCLES: f64 = 2e6;

/// The cycles of the constant-amplitude fatigue limit, for normal stress.
const KNEE_CYCLES: f64 = 5e6;

/// The cycles of the cut-off limit.
const CUTOFF_CYCLES: f64 = 1e8;

/// A two-slope S–N curve with a cut-off.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Curve {
    /// The detail category: the stress range at 2 × 10⁶ cycles.
    pub category: Pascals,
    /// The slope above the knee, m₁.
    pub upper_slope: f64,
    /// The slope between the knee and the cut-off, m₂.
    pub lower_slope: f64,
    /// The cycles at the knee.
    pub knee_cycles: f64,
}

impl Curve {
    /// A steel detail under normal stress (EN 1993-1-9 §7.1, Figure 7.1): m₁ = 3 to 5 × 10⁶, m₂ = 5 to 10⁸.
    #[must_use]
    pub const fn steel(category: Pascals) -> Self {
        Self { category, upper_slope: 3.0, lower_slope: 5.0, knee_cycles: KNEE_CYCLES }
    }

    /// A steel weld or bolt under shear stress (EN 1993-1-9 §7.1, Figure 7.2): m = 5 from Δτ_C to 10⁸.
    #[must_use]
    pub const fn shear(category: Pascals) -> Self {
        Self { category, upper_slope: 5.0, lower_slope: 5.0, knee_cycles: CATEGORY_CYCLES }
    }

    /// An aluminium detail (EN 1999-1-3 §6.2): its own m₁ to 5 × 10⁶, then m₂ = m₁ + 2 to 10⁸.
    #[must_use]
    pub fn aluminium(category: Pascals, slope: f64) -> Self {
        Self { category, upper_slope: slope, lower_slope: slope + 2.0, knee_cycles: KNEE_CYCLES }
    }

    /// The curve of a detail that lasts `share` times as many cycles above the knee as this one's: it stands that far up in
    /// stress, `share^(1/m₁)`, its cut-off with it.
    #[must_use]
    pub fn lasting(self, share: f64) -> Self {
        Self { category: self.category * det::pow(det::max(share, 0.0), 1.0 / self.upper_slope), ..self }
    }

    /// The stress range at the knee, Δσ_D.
    #[must_use]
    pub fn knee(&self) -> Pascals {
        self.category * det::pow(CATEGORY_CYCLES / self.knee_cycles, 1.0 / self.upper_slope)
    }

    /// The cut-off limit Δσ_L: no range below it does any damage.
    #[must_use]
    pub fn cutoff(&self) -> Pascals {
        self.knee() * det::pow(self.knee_cycles / CUTOFF_CYCLES, 1.0 / self.lower_slope)
    }

    /// The cycles to failure at a constant stress range, or `None` below the cut-off.
    #[must_use]
    pub fn cycles(&self, range: Pascals) -> Option<f64> {
        let knee = self.knee();
        if range.value() >= knee.value() {
            Some(CATEGORY_CYCLES * det::pow(self.category.value() / range.value(), self.upper_slope))
        } else if range.value() >= self.cutoff().value() && range.value() > 0.0 {
            Some(self.knee_cycles * det::pow(knee.value() / range.value(), self.lower_slope))
        } else {
            None
        }
    }

    /// The Palmgren–Miner damage of one cycle at this range, 1 / N, and zero below the cut-off.
    #[must_use]
    pub fn damage(&self, range: Pascals) -> f64 {
        self.cycles(range).map_or(0.0, |cycles| 1.0 / cycles)
    }
}

#[cfg(test)]
mod tests;
