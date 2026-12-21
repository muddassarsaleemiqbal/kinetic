//! Pandolf's terrain factor `η`: how much harder a surface is to walk on than a paved road.

use kn_units::Meters;

/// The deepest snow's factor: deeper snow is waded, not walked (`person-physiology-camera.md` §1.1's cap).
const SNOW_CAP: f64 = 3.5;

/// The ground a person walks on, as Pandolf's terrain classes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Surface {
    /// Asphalt, concrete, a deck or a floor: `η = 1.0` (Pandolf et al. 1977's blacktop).
    Paved,
    /// A dirt road or compacted gravel: `η = 1.1`.
    Dirt,
    /// Light brush: `η = 1.2`.
    LightBrush,
    /// Loose gravel, ploughed loam or heavy brush: `η = 1.5`.
    Loose,
    /// Saturated clay mud or a peat bog: `η = 1.8` (Pandolf's swampy bog).
    Bog,
    /// Loose dry sand: `η = 2.1`.
    Sand,
    /// Snow of a depth: `η = 1.30 + 0.082 D` with `D` the boot's sinkage in cm (Pandolf, Haisman & Goldman,
    /// "Metabolic energy expenditure and terrain coefficients for walking on snow", *Ergonomics* 19(6), 1976), at
    /// most 3.5.
    Snow {
        /// How deep the boot sinks.
        depth: Meters,
    },
}

impl Surface {
    /// Pandolf's terrain factor `η` of the surface.
    #[must_use]
    pub fn factor(self) -> f64 {
        match self {
            Self::Paved => 1.0,
            Self::Dirt => 1.1,
            Self::LightBrush => 1.2,
            Self::Loose => 1.5,
            Self::Bog => 1.8,
            Self::Sand => 2.1,
            Self::Snow { depth } => (1.30 + 0.082 * (depth.value().max(0.0) * 100.0)).min(SNOW_CAP),
        }
    }
}
