//! Deterministic scalar functions.
//!
//! Each function wraps pure-Rust `libm` (by way of `kn-libm`: powers and logarithms are our own), which computes the same bits on
//! every target. The `f64` inherent methods
//! (`f64::sin`, `f64::exp`, ...) call the platform's maths library instead, and Windows and macOS disagree in the
//! last bit for some inputs, which is enough to make a deterministic simulation diverge. Simulation crates use
//! this module, and `kn-guard` finds any call of an inherent method outside the tests (`docs/decisions.md` §1512).
//!
//! `sqrt`, `abs`, `floor`, `ceil`, `round` and `mul_add` are exactly specified by IEEE 754, so the inherent
//! methods are already deterministic; `sqrt` is re-exported here only so call sites can use one module.

use kn_units::Radians;

/// Sine of an angle in radians.
#[must_use]
pub fn sin(x: f64) -> f64 {
    libm::sin(x)
}

/// Cosine of an angle in radians.
#[must_use]
pub fn cos(x: f64) -> f64 {
    libm::cos(x)
}

/// Sine and cosine together.
#[must_use]
pub fn sin_cos(x: f64) -> (f64, f64) {
    libm::sincos(x)
}

/// Tangent of an angle in radians.
#[must_use]
pub fn tan(x: f64) -> f64 {
    libm::tan(x)
}

/// Arc sine, in radians. NaN outside `[-1, 1]`.
#[must_use]
pub fn asin(x: f64) -> f64 {
    libm::asin(x)
}

/// Arc cosine, in radians. NaN outside `[-1, 1]`.
#[must_use]
pub fn acos(x: f64) -> f64 {
    libm::acos(x)
}

/// Arc tangent, in radians.
#[must_use]
pub fn atan(x: f64) -> f64 {
    libm::atan(x)
}

/// Four-quadrant arc tangent of `y / x`, in radians.
#[must_use]
pub fn atan2(y: f64, x: f64) -> f64 {
    libm::atan2(y, x)
}

/// The angle of the vector `(x, y)` as a typed angle.
#[must_use]
pub fn angle_of(y: f64, x: f64) -> Radians {
    Radians::new(atan2(y, x))
}

/// e raised to `x`.
#[must_use]
pub fn exp(x: f64) -> f64 {
    libm::exp(x)
}

/// Natural logarithm.
#[must_use]
pub fn ln(x: f64) -> f64 {
    libm::log(x)
}

/// Base-10 logarithm.
#[must_use]
pub fn log10(x: f64) -> f64 {
    libm::log10(x)
}

/// `base` raised to `exponent`.
#[must_use]
pub fn pow(base: f64, exponent: f64) -> f64 {
    libm::pow(base, exponent)
}

/// Hyperbolic tangent (used by smooth saturation curves, for example tyre and clutch models).
#[must_use]
pub fn tanh(x: f64) -> f64 {
    libm::tanh(x)
}

/// `sqrt(x² + y²)` without intermediate overflow or underflow.
#[must_use]
pub fn hypot(x: f64, y: f64) -> f64 {
    libm::hypot(x, y)
}

/// Cube root.
#[must_use]
pub fn cbrt(x: f64) -> f64 {
    libm::cbrt(x)
}

/// Square root. IEEE 754 requires it to be correctly rounded, so this is identical on every platform.
#[must_use]
pub fn sqrt(x: f64) -> f64 {
    x.sqrt()
}

/// Deterministic minimum: NaN if either input is NaN, and `-0.0` is less than `+0.0` (the inherent `f64::min` may
/// return either zero).
#[must_use]
pub fn min(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a < b || (a == b && a.is_sign_negative()) {
        a
    } else {
        b
    }
}

/// Deterministic maximum: NaN if either input is NaN, and `+0.0` is greater than `-0.0`.
#[must_use]
pub fn max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a > b || (a == b && a.is_sign_positive()) {
        a
    } else {
        b
    }
}

/// `x` limited to `[lo, hi]`, deterministic; with `lo > hi` the result is `hi`.
#[must_use]
pub fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
    min(max(x, lo), hi)
}
