//! A driven earth rod: its resistance R₀ = ρ / (2 π L) · (ln(8 L / d) − 1) (Dwight 1936, *Electrical Engineering*
//! 55(12):1319–1328; IEEE Std 142), in ground of the resistivities of IEEE Std 80's table of earths; and what it has
//! under a stroke's current, whose field breaks the soil round it down: R = R₀ / √(1 + I / I_g) with
//! I_g = E₀ ρ / (2 π R₀²) and E₀ = 400 kV/m (CIGRE TB 63, 1991; for electrodes up to 30 m).

use kn_math::det;
use kn_units::{Amps, Meters, Ohms};

/// The field that breaks soil down, V/m.
pub(crate) const BREAKDOWN: f64 = 400.0e3;

/// The ground a rod is driven into.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Earth {
    /// Wet organic soil, 10 Ω·m.
    Wet,
    /// Moist soil, 100 Ω·m.
    Moist,
    /// Dry soil, 1,000 Ω·m.
    Dry,
    /// Bedrock, 10,000 Ω·m.
    Rock,
}

/// What an electrode of `still` ohms, in what has a `resistivity` of so many Ω·m, has left under a stroke of `peak`.
pub(crate) fn broken_down(still: Ohms, resistivity: f64, peak: Amps) -> Ohms {
    let still = still.value();
    let limit = BREAKDOWN * resistivity / (core::f64::consts::TAU * still * still);
    Ohms::new(still / det::sqrt(1.0 + peak.value().abs() / limit))
}

impl Earth {
    /// Its resistivity, Ω·m.
    pub(crate) const fn resistivity(self) -> f64 {
        match self {
            Self::Wet => 10.0,
            Self::Moist => 100.0,
            Self::Dry => 1_000.0,
            Self::Rock => 10_000.0,
        }
    }
}

/// A rod driven its whole length into the ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rod {
    /// Its length.
    pub length: Meters,
    /// Its diameter.
    pub diameter: Meters,
}

impl Rod {
    /// Its resistance in `earth` to a small current.
    #[must_use]
    pub fn resistance(&self, earth: Earth) -> Ohms {
        let (l, d) = (self.length.value(), self.diameter.value());
        Ohms::new(earth.resistivity() / (core::f64::consts::TAU * l) * (det::ln(8.0 * l / d) - 1.0))
    }

    /// Its resistance in `earth` to a stroke of `peak`.
    #[must_use]
    pub fn struck(&self, earth: Earth, peak: Amps) -> Ohms {
        broken_down(self.resistance(earth), earth.resistivity(), peak)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 3 m rod of 16 mm: ln(1,500) − 1 = 6.3132 over 2 π × 3 gives 0.33493 Ω per Ω·m. In dry soil that is 334.93 Ω,
    /// and 31 kA past its I_g of 4×10⁸ / (2 π × 334.93²) = 567.5 A leave 334.93 / √(1 + 54.62) = 44.91 Ω.
    #[test]
    fn a_rod_in_dry_soil_and_wet() {
        let rod = Rod { length: Meters::new(3.0), diameter: Meters::new(0.016) };
        let near = |a: Ohms, b: f64| (a.value() / b - 1.0).abs() < 1e-3;
        assert!(near(rod.resistance(Earth::Wet), 3.3493) && near(rod.resistance(Earth::Dry), 334.93));
        assert!(near(rod.struck(Earth::Dry, Amps::new(31.0e3)), 44.91));
    }
}
