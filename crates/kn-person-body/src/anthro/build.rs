//! A person's build: stature, bare mass and the gear they wear.

use kn_units::{Kilograms, Meters};

use super::row;
use crate::skeleton::Segment;

/// The shortest stature built: ISO 7250-1 / ANSUR II's 5th percentile (`person-body-balance.md` §1.2).
pub const SHORTEST: Meters = Meters::new(1.53);
/// The tallest: the 95th percentile.
pub const TALLEST: Meters = Meters::new(1.88);
/// The lightest whole body, gear included: the 5th percentile.
pub const LIGHTEST: Kilograms = Kilograms::new(52.0);
/// The heaviest: the 95th percentile.
pub const HEAVIEST: Kilograms = Kilograms::new(102.0);

/// Why a build was refused.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BuildError {
    /// The stature lies outside the 5th to 95th percentile, [`SHORTEST`] to [`TALLEST`].
    Stature(Meters),
    /// The whole mass, gear included, lies outside [`LIGHTEST`] to [`HEAVIEST`].
    Mass(Kilograms),
}

/// A person's size: the inputs every segment scales from.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Build {
    stature: Meters,
    mass: Kilograms,
}

impl Build {
    /// The 50th-percentile work-clothed operator: 1.755 m, 77.5 kg bare plus 2.5 kg of workwear and boots
    /// (`person-body-balance.md` §1.2).
    pub const REFERENCE: Self = Self { stature: Meters::new(1.755), mass: Kilograms::new(80.0) };

    /// A build of `stature` and whole mass `mass` (gear included), inside the 5th to 95th percentile.
    ///
    /// # Errors
    ///
    /// [`BuildError`] when either lies outside that envelope.
    pub fn new(stature: Meters, mass: Kilograms) -> Result<Self, BuildError> {
        if !(stature >= SHORTEST && stature <= TALLEST) {
            return Err(BuildError::Stature(stature));
        }
        if !(mass >= LIGHTEST && mass <= HEAVIEST) {
            return Err(BuildError::Mass(mass));
        }
        Ok(Self { stature, mass })
    }

    /// The stature.
    #[must_use]
    pub fn stature(&self) -> Meters {
        self.stature
    }

    /// The whole mass, gear included.
    #[must_use]
    pub fn mass(&self) -> Kilograms {
        self.mass
    }

    /// The gear worn, the same on every build: 2.5 kg.
    #[must_use]
    pub fn gear(&self) -> Kilograms {
        Kilograms::new(Segment::ALL.iter().map(|s| row(*s).gear_kg).sum())
    }

    /// The bare body mass.
    #[must_use]
    pub fn bare_mass(&self) -> Kilograms {
        self.mass - self.gear()
    }

    /// The mass of `segment`: its share of the bare mass and the gear it wears.
    #[must_use]
    pub fn segment_mass(&self, segment: Segment) -> Kilograms {
        let row = row(segment);
        Kilograms::new(row.mass_fraction * self.bare_mass().value() + row.gear_kg)
    }

    /// The length of `segment` as de Leva gives it (before the standing stack is fitted to the stature; see
    /// [`crate::Layout`]).
    #[must_use]
    pub fn segment_length(&self, segment: Segment) -> Meters {
        Meters::new(row(segment).length_ratio * self.stature.value())
    }
}
