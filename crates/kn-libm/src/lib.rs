//! The mathematical functions of the simulation, the same bits on every machine: the pure-Rust `libm` crate's, but for `log`, `exp` and
//! `pow`, which are our own (`power.rs`, decision §1465), and `sqrt` and `fabs`, which IEEE 754 leaves no choice in and the processor has.
//!
//! The workspace names this crate `libm`, so that every `libm::pow` in it is ours and none is missed.
//!
//! Foundation layer (plan, section 19.2): it depends on nothing of ours.

mod power;

pub use libm::*;
pub use power::{exp, ln as log, pow};

/// The square root. IEEE 754 requires it to be correctly rounded, so this is identical on every machine.
#[must_use]
#[inline]
pub fn sqrt(x: f64) -> f64 {
    x.sqrt()
}

/// The absolute value, exact.
#[must_use]
#[inline]
pub const fn fabs(x: f64) -> f64 {
    x.abs()
}
