//! The three phases' reference angles.

use kn_math::Complex;

/// The phase angles of A, B and C.
pub(crate) fn phase(k: usize) -> Complex {
    let angle = match k {
        0 => 0.0,
        1 => -2.0 * core::f64::consts::FRAC_PI_3,
        _ => 2.0 * core::f64::consts::FRAC_PI_3,
    };
    Complex::polar(1.0, angle)
}
