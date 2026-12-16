//! Absolute temperature, kept separate from temperature differences.

use crate::DeltaKelvin;

/// Offset between kelvin and degrees Celsius.
const CELSIUS_OFFSET: f64 = 273.15;

/// An absolute temperature in kelvin (K), never below absolute zero.
///
/// Absolute temperatures are affine: subtracting two gives a [`DeltaKelvin`], and adding a [`DeltaKelvin`] gives a
/// new absolute temperature. Adding two absolute temperatures is meaningless and does not compile.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd, serde::Serialize, serde::Deserialize)]
#[serde(transparent)]
#[repr(transparent)]
pub struct Kelvin(f64);

impl Kelvin {
    /// Absolute zero, 0 K.
    pub const ABSOLUTE_ZERO: Self = Self(0.0);
    /// Standard ambient temperature, 20 °C (293.15 K).
    pub const STANDARD_AMBIENT: Self = Self(293.15);

    /// An absolute temperature in kelvin. `None` if it is below absolute zero or not finite. `-0.0` is stored as
    /// `+0.0`, so a `Kelvin` never carries a negative sign.
    #[must_use]
    pub const fn new(kelvin: f64) -> Option<Self> {
        // `-0.0 + 0.0 == +0.0` under round-to-nearest; every other value is unchanged.
        if kelvin.is_finite() && kelvin >= 0.0 { Some(Self(kelvin + 0.0)) } else { None }
    }

    /// From degrees Celsius. `None` if below absolute zero or not finite.
    #[must_use]
    pub const fn from_celsius(celsius: f64) -> Option<Self> {
        Self::new(celsius + CELSIUS_OFFSET)
    }

    /// The value in kelvin.
    #[must_use]
    pub const fn value(self) -> f64 {
        self.0
    }

    /// The value in degrees Celsius.
    #[must_use]
    pub const fn to_celsius(self) -> f64 {
        self.0 - CELSIUS_OFFSET
    }

    /// Adds a difference, stopping at absolute zero instead of going below it. A NaN difference also gives
    /// absolute zero, so a `Kelvin` can never hold NaN; solvers catch non-finite values before this point.
    #[must_use]
    pub const fn saturating_add(self, delta: DeltaKelvin) -> Self {
        let t = self.0 + delta.value();
        if t > 0.0 { Self(t) } else { Self::ABSOLUTE_ZERO }
    }
}

impl core::fmt::Display for Kelvin {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Display::fmt(&self.0, f)?;
        f.write_str(" K")
    }
}

impl core::ops::Sub for Kelvin {
    type Output = DeltaKelvin;
    fn sub(self, rhs: Self) -> DeltaKelvin {
        DeltaKelvin::new(self.0 - rhs.0)
    }
}

/// Adding a difference saturates at absolute zero, so a [`Kelvin`] can never hold an impossible value.
impl core::ops::Add<DeltaKelvin> for Kelvin {
    type Output = Self;
    fn add(self, rhs: DeltaKelvin) -> Self {
        self.saturating_add(rhs)
    }
}

/// Subtracting a difference saturates at absolute zero.
impl core::ops::Sub<DeltaKelvin> for Kelvin {
    type Output = Self;
    fn sub(self, rhs: DeltaKelvin) -> Self {
        self.saturating_add(-rhs)
    }
}

impl core::ops::AddAssign<DeltaKelvin> for Kelvin {
    fn add_assign(&mut self, rhs: DeltaKelvin) {
        *self = self.saturating_add(rhs);
    }
}

impl core::ops::SubAssign<DeltaKelvin> for Kelvin {
    fn sub_assign(&mut self, rhs: DeltaKelvin) {
        *self = self.saturating_add(-rhs);
    }
}
