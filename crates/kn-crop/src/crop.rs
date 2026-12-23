//! Dry crop pressed together (`docs/decisions.md` §987).

use kn_units::{KilogramsPerCubicMeter, Pascals};

/// A dry crop: the density that a pressure of `p` kilopascals brings it to is `k pⁿ`, the form of J. W. Jones that rolled alfalfa in a round baler follows
/// (Fang et al., *BioResources* 14(2):3860, 2019) and of D. W. Hofstetter and J. Liu's plunger tests on straw (ASABE Paper 1110639, 2011).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Crop {
    /// `k`, the density a kilopascal brings it to, kg/m³.
    pub at_one: KilogramsPerCubicMeter,
    /// `n`.
    pub power: f64,
    /// The coefficient of friction of it on steel.
    pub friction: f64,
}

impl Crop {
    /// Alfalfa hay at some 20 % moisture: `ln ρ = 0.24 ln p + 4.33` (Fang et al. 2019, the mean of their runs). Its friction on steel is an estimate inside the 0.2 to 0.4 usual for dry forage.
    pub const HAY: Self = Self { at_one: KilogramsPerCubicMeter::new(75.9), power: 0.24, friction: 0.3 };
    /// Wheat straw: `ρ = 38.79 p^0.293` (Hofstetter and Liu 2011).
    pub const STRAW: Self = Self { at_one: KilogramsPerCubicMeter::new(38.79), power: 0.293, friction: 0.3 };

    /// What it pushes back with at density `dense`.
    #[must_use]
    pub fn pressure(&self, dense: KilogramsPerCubicMeter) -> Pascals {
        let over = (dense.value() / self.at_one.value()).max(0.0);
        Pascals::new(1e3 * libm::pow(over, 1.0 / self.power))
    }

    /// The density that `pressure` brings it to.
    #[must_use]
    pub fn density(&self, pressure: Pascals) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(self.at_one.value() * libm::pow(1e-3 * pressure.value().max(0.0), self.power))
    }
}
