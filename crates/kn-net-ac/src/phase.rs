//! The three phases' reference angles.

use kn_math::Complex;

/// The phase angles of A, B and C.
pub(crate) fn phase(k: usize) -> Complex {
    Complex::third(k)
}
