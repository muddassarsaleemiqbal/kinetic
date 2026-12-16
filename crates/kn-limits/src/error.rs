//! Why a body was refused.

use core::fmt;

use kn_units::{KilogramsPerCubicMeter, Meters};

use crate::{DENSEST_DENSITY, LIGHTEST_DENSITY, SMALLEST_PART};

/// Why a body was refused.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BodyError {
    /// A dimension of its shape is below [`SMALLEST_PART`] (or not finite).
    TooSmall {
        /// Its smallest dimension.
        size: Meters,
    },
    /// Its density, or its given mass over its shape's volume, is outside [`LIGHTEST_DENSITY`] to
    /// [`DENSEST_DENSITY`] (or not finite).
    Density {
        /// The density it would have.
        density: KilogramsPerCubicMeter,
    },
    /// Its pose, velocity or angular velocity is not finite.
    NotFinite,
}

impl fmt::Display for BodyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::TooSmall { size } => write!(
                f,
                "a part {:.4} m across is smaller than the smallest real part, {} m",
                size.value(),
                SMALLEST_PART.value()
            ),
            Self::Density { density } => write!(
                f,
                "a density of {:.4e} kg/m³ is outside real materials', {} to {} kg/m³",
                density.value(),
                LIGHTEST_DENSITY.value(),
                DENSEST_DENSITY.value()
            ),
            Self::NotFinite => write!(f, "a part's pose or velocity is not a finite number"),
        }
    }
}

impl core::error::Error for BodyError {}
