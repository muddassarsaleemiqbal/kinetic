//! The ranges and their checks.

use kn_units::{KilogramsPerCubicMeter, Meters};

use crate::BodyError;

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

/// Whether a part whose smallest dimension is `size` exists: at least [`SMALLEST_PART`], and finite.
///
/// # Errors
///
/// [`BodyError::TooSmall`] when it is below, or not a finite number.
pub fn check_size(size: Meters) -> Result<(), BodyError> {
    if size.value().is_finite() && size >= SMALLEST_PART { Ok(()) } else { Err(BodyError::TooSmall { size }) }
}

/// Whether `density` is a real material's, [`LIGHTEST_DENSITY`] to [`DENSEST_DENSITY`] within rounding: a
/// material's density times a volume, divided by it again, can land an ulp outside.
///
/// # Errors
///
/// [`BodyError::Density`] when it is outside, or not a finite number.
pub fn check_density(density: KilogramsPerCubicMeter) -> Result<(), BodyError> {
    let range = LIGHTEST_DENSITY.value() * (1.0 - ROUNDING)..=DENSEST_DENSITY.value() * (1.0 + ROUNDING);
    if range.contains(&density.value()) { Ok(()) } else { Err(BodyError::Density { density }) }
}

/// Whether two moving bodies of masses `a` and `b` (kg) may be joined: the heavier at most
/// [`LARGEST_MASS_RATIO`] times the lighter. False when either is not a number.
#[must_use]
pub fn ratio_allowed(a: f64, b: f64) -> bool {
    let (light, heavy) = if a <= b { (a, b) } else { (b, a) };
    light > 0.0 && heavy <= LARGEST_MASS_RATIO * light
}
