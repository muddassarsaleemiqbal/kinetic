//! The [`Quantity`] trait and the macro that defines each quantity type.

/// Behaviour shared by every linear quantity (everything except the absolute [`Kelvin`](crate::Kelvin)).
///
/// Generic code (port contracts, validation suites, solvers) uses this trait to work with any quantity.
pub trait Quantity:
    Copy
    + Default
    + PartialEq
    + PartialOrd
    + core::fmt::Debug
    + core::fmt::Display
    + core::ops::Add<Output = Self>
    + core::ops::Sub<Output = Self>
    + core::ops::Neg<Output = Self>
    + core::ops::Mul<f64, Output = Self>
    + core::ops::Div<f64, Output = Self>
    + core::ops::Div<Self, Output = f64>
{
    /// The SI unit symbol, for example `"V"`.
    const SYMBOL: &'static str;
    /// The zero value.
    const ZERO: Self;
    /// Wraps a value given in SI units.
    fn from_si(value: f64) -> Self;
    /// The value in SI units.
    fn si(self) -> f64;
}

/// Deterministic minimum: NaN if either input is NaN, and `-0.0` is less than `+0.0`.
#[must_use]
pub(crate) const fn det_min(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        return f64::NAN;
    }
    if a < b {
        a
    } else if b < a {
        b
    } else if a.is_sign_negative() {
        a
    } else {
        b
    }
}

/// Deterministic maximum: NaN if either input is NaN, and `+0.0` is greater than `-0.0`.
#[must_use]
pub(crate) const fn det_max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        return f64::NAN;
    }
    if a > b {
        a
    } else if b > a {
        b
    } else if a.is_sign_positive() {
        a
    } else {
        b
    }
}

/// Defines a linear quantity newtype with its SI symbol, constructors, comparisons and same-kind arithmetic.
macro_rules! quantity {
    ($(#[$meta:meta])* $name:ident, $symbol:literal) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug, Default, PartialEq, PartialOrd, serde::Serialize, serde::Deserialize)]
        #[serde(transparent)]
        #[repr(transparent)]
        pub struct $name(f64);

        impl $name {
            /// The zero value.
            pub const ZERO: Self = Self(0.0);
            /// The SI unit symbol.
            pub const SYMBOL: &'static str = $symbol;

            /// Wraps a value given in SI units.
            #[must_use]
            pub const fn new(value: f64) -> Self {
                Self(value)
            }

            /// The value in SI units.
            #[must_use]
            pub const fn value(self) -> f64 {
                self.0
            }

            /// Absolute value.
            #[must_use]
            pub const fn abs(self) -> Self {
                Self(self.0.abs())
            }

            /// The smaller of two values, deterministic on every platform (NaN if either is NaN).
            #[must_use]
            pub const fn min(self, other: Self) -> Self {
                Self($crate::quantity::det_min(self.0, other.0))
            }

            /// The larger of two values, deterministic on every platform (NaN if either is NaN).
            #[must_use]
            pub const fn max(self, other: Self) -> Self {
                Self($crate::quantity::det_max(self.0, other.0))
            }

            /// Limits the value to `[lo, hi]`. Never panics: with `lo > hi` the result is `hi`.
            #[must_use]
            pub const fn clamp(self, lo: Self, hi: Self) -> Self {
                self.max(lo).min(hi)
            }

            /// `true` unless the value is infinite or NaN.
            #[must_use]
            pub const fn is_finite(self) -> bool {
                self.0.is_finite()
            }

            /// `true` if the value is NaN.
            #[must_use]
            pub const fn is_nan(self) -> bool {
                self.0.is_nan()
            }

            /// `true` if `self` and `other` differ by at most `rel_tol` relative to the larger magnitude, or are
            /// both exactly zero. Validation suites use this to state their tolerance.
            #[must_use]
            pub fn is_close(self, other: Self, rel_tol: f64) -> bool {
                let diff = (self.0 - other.0).abs();
                let scale = $crate::quantity::det_max(self.0.abs(), other.0.abs());
                diff <= rel_tol * scale
            }
        }

        impl $crate::Quantity for $name {
            const SYMBOL: &'static str = $symbol;
            const ZERO: Self = Self(0.0);
            fn from_si(value: f64) -> Self {
                Self(value)
            }
            fn si(self) -> f64 {
                self.0
            }
        }

        impl core::fmt::Display for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                core::fmt::Display::fmt(&self.0, f)?;
                f.write_str(" ")?;
                f.write_str($symbol)
            }
        }

        impl core::ops::Add for $name {
            type Output = Self;
            fn add(self, rhs: Self) -> Self {
                Self(self.0 + rhs.0)
            }
        }

        impl core::ops::Sub for $name {
            type Output = Self;
            fn sub(self, rhs: Self) -> Self {
                Self(self.0 - rhs.0)
            }
        }

        impl core::ops::Neg for $name {
            type Output = Self;
            fn neg(self) -> Self {
                Self(-self.0)
            }
        }

        impl core::ops::AddAssign for $name {
            fn add_assign(&mut self, rhs: Self) {
                self.0 += rhs.0;
            }
        }

        impl core::ops::SubAssign for $name {
            fn sub_assign(&mut self, rhs: Self) {
                self.0 -= rhs.0;
            }
        }

        impl core::ops::Mul<f64> for $name {
            type Output = Self;
            fn mul(self, rhs: f64) -> Self {
                Self(self.0 * rhs)
            }
        }

        impl core::ops::Mul<$name> for f64 {
            type Output = $name;
            fn mul(self, rhs: $name) -> $name {
                $name(self * rhs.0)
            }
        }

        impl core::ops::MulAssign<f64> for $name {
            fn mul_assign(&mut self, rhs: f64) {
                self.0 *= rhs;
            }
        }

        impl core::ops::Div<f64> for $name {
            type Output = Self;
            fn div(self, rhs: f64) -> Self {
                Self(self.0 / rhs)
            }
        }

        impl core::ops::DivAssign<f64> for $name {
            fn div_assign(&mut self, rhs: f64) {
                self.0 /= rhs;
            }
        }

        /// Same-kind division gives a plain ratio.
        impl core::ops::Div for $name {
            type Output = f64;
            fn div(self, rhs: Self) -> f64 {
                self.0 / rhs.0
            }
        }

        impl core::iter::Sum for $name {
            fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
                iter.fold(Self::ZERO, |acc, x| acc + x)
            }
        }

        impl<'a> core::iter::Sum<&'a $name> for $name {
            fn sum<I: Iterator<Item = &'a Self>>(iter: I) -> Self {
                iter.fold(Self::ZERO, |acc, x| acc + *x)
            }
        }
    };
}
