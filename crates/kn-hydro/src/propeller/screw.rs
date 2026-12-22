//! Either kind of screw on a shaft.

use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, RadiansPerSecond};

use super::{BSeries, Ducted, Immersion, Loads};

/// A screw, open or in a nozzle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Screw {
    /// An open B-series screw.
    Open(BSeries),
    /// A Ka-series screw in a nozzle.
    Ducted(Ducted),
}

impl Screw {
    /// Its diameter.
    #[must_use]
    pub const fn diameter(&self) -> Meters {
        match self {
            Self::Open(s) => s.diameter,
            Self::Ducted(s) => s.diameter,
        }
    }

    /// [`BSeries::loads`] or [`Ducted::loads`]' whole.
    #[must_use]
    pub fn loads(
        &self,
        density: KilogramsPerCubicMeter,
        shaft: RadiansPerSecond,
        inflow: MetersPerSecond,
        immersion: &Immersion,
    ) -> Loads {
        match self {
            Self::Open(s) => s.loads(density, shaft, inflow, immersion),
            Self::Ducted(s) => s.loads(density, shaft, inflow, immersion).0,
        }
    }
}
