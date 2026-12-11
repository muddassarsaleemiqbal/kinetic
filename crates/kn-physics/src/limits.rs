//! The real-world ranges the core simulates, in one place (owner, 2026-12-11; `docs/decisions.md` §19). A player
//! builds only what exists, so a body or joint outside them is refused with an error rather than simulated, and the
//! fuzzer draws only from inside them.
//!
//! - **Size:** a part's smallest dimension is at least 5 mm, the builder's smallest real part (owner).
//! - **Density:** from 1 kg/m³, the order of the lightest foams and aerogels (silica aerogels reach a few kg/m³:
//!   Hüsing and Schubert, "Aerogels: airy materials: chemistry, structure, and properties", *Angewandte Chemie
//!   International Edition* 37, 22-45, 1998), to 22,600 kg/m³, osmium's 22.59 g/cm³ at 20 °C
//!   (*CRC Handbook of Chemistry and Physics*, "Density of the elements"), the densest element. A body given its
//!   mass outright (a rigid group) is held to the same range over its shape's volume.
//! - **Mass ratio across a joint:** at most 10,000 between the two moving bodies it joins: a 5 kg sling link under a
//!   50 t lift, or a 10 g lever on a 100 kg part. Scene A's slings, 5 kg links under 4.6 t, are 1 to 920. A joint to a
//!   static body has no ratio.

use core::fmt;

use kn_units::{KilogramsPerCubicMeter, Meters};

use crate::{BodyDesc, BodyKind, MassProperties};

/// The smallest dimension a part may have.
pub const SMALLEST_PART: Meters = Meters::new(0.005);
/// The lightest material.
pub const LIGHTEST_DENSITY: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.0);
/// The densest material: osmium's.
pub const DENSEST_DENSITY: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(22_600.0);
/// The largest ratio of the heavier to the lighter of two moving bodies a joint may join.
pub const LARGEST_MASS_RATIO: f64 = 10_000.0;

/// The relative rounding allowed at the density range's ends.
const ROUNDING: f64 = 1e-9;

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

/// Whether `desc` is a body that exists: every dimension at least [`SMALLEST_PART`] and, for a moving body, its
/// density (its material's, or its given mass over its volume) within real materials'.
///
/// # Errors
///
/// The first range it is outside.
pub fn check_body(desc: &BodyDesc) -> Result<(), BodyError> {
    let pose = desc.pose.position.is_finite() && desc.pose.rotation.is_finite();
    if !(pose && desc.velocity.is_finite() && desc.angular_velocity.is_finite()) {
        return Err(BodyError::NotFinite);
    }
    let h = desc.shape.local_half_extents();
    let size = 2.0 * kn_math::det::min(h.x, kn_math::det::min(h.y, h.z));
    if !size.is_finite() || size < SMALLEST_PART.value() {
        return Err(BodyError::TooSmall { size: Meters::new(size) });
    }
    if desc.kind == BodyKind::Static {
        return Ok(());
    }
    let mass = desc.mass.unwrap_or_else(|| MassProperties::of(&desc.shape, &desc.material));
    // Within rounding: a material's density times the volume, divided by it again, can land an ulp outside.
    let density = mass.mass.value() / desc.shape.volume().value();
    let range = LIGHTEST_DENSITY.value() * (1.0 - ROUNDING)..=DENSEST_DENSITY.value() * (1.0 + ROUNDING);
    if !range.contains(&density) {
        return Err(BodyError::Density { density: KilogramsPerCubicMeter::new(density) });
    }
    Ok(())
}

/// Whether two moving bodies of masses `a` and `b` (kg) may be joined: the heavier at most
/// [`LARGEST_MASS_RATIO`] times the lighter.
#[must_use]
pub fn ratio_allowed(a: f64, b: f64) -> bool {
    let (light, heavy) = (kn_math::det::min(a, b), kn_math::det::max(a, b));
    light > 0.0 && heavy <= LARGEST_MASS_RATIO * light
}
