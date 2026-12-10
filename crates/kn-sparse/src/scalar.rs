//! The two kinds of number the solver works in: real (DC, fluids, heat) and complex (AC phasors).

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

use kn_math::Complex;

/// A field the solver can factorise over.
pub trait Scalar:
    Copy
    + Default
    + core::fmt::Debug
    + PartialEq
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
    + Send
    + Sync
    + 'static
{
    /// Zero.
    const ZERO: Self;
    /// One.
    const ONE: Self;
    /// A real number.
    fn real(x: f64) -> Self;
    /// The magnitude.
    fn magnitude(self) -> f64;
    /// `true` if every part is finite.
    fn finite(self) -> bool;
    /// The real and imaginary parts (a real number's second is zero).
    fn parts(self) -> [f64; 2];
}

impl Scalar for f64 {
    const ZERO: Self = 0.0;
    const ONE: Self = 1.0;
    fn real(x: f64) -> Self {
        x
    }
    fn magnitude(self) -> f64 {
        self.abs()
    }
    fn finite(self) -> bool {
        self.is_finite()
    }
    fn parts(self) -> [f64; 2] {
        [self, 0.0]
    }
}

impl Scalar for Complex {
    const ZERO: Self = Complex::ZERO;
    const ONE: Self = Complex::ONE;
    fn real(x: f64) -> Self {
        Complex::real(x)
    }
    fn magnitude(self) -> f64 {
        self.abs()
    }
    fn finite(self) -> bool {
        self.is_finite()
    }
    fn parts(self) -> [f64; 2] {
        [self.re, self.im]
    }
}
