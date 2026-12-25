//! Complex numbers for AC phasors (Grainger & Stevenson, *Power System Analysis*, ch. 1): a value `re + j·im`,
//! with `j² = −1`. Basic arithmetic is exact IEEE 754; the angle and polar form go through `libm`.

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// A complex number `re + j·im`.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Complex {
    /// The real part.
    pub re: f64,
    /// The imaginary part.
    pub im: f64,
}

impl Complex {
    /// Zero.
    pub const ZERO: Self = Self { re: 0.0, im: 0.0 };
    /// One.
    pub const ONE: Self = Self { re: 1.0, im: 0.0 };
    /// The imaginary unit, `j`.
    pub const J: Self = Self { re: 0.0, im: 1.0 };

    /// `re + j·im`.
    #[must_use]
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    /// A real number.
    #[must_use]
    pub const fn real(re: f64) -> Self {
        Self { re, im: 0.0 }
    }

    /// From magnitude and angle (radians): `r·(cos θ + j sin θ)`.
    #[must_use]
    pub fn polar(r: f64, theta: f64) -> Self {
        let (s, c) = libm::sincos(theta);
        Self { re: r * c, im: r * s }
    }

    /// Phase `k` of three: a unit at no angle for 0, a third of a turn behind for 1 and ahead for the rest. The very numbers
    /// [`Complex::polar`] gives, which a farm's twenty generators asked it for 400 times a step (§1582).
    #[must_use]
    pub const fn third(k: usize) -> Self {
        // `cos` and `sin` of the double nearest to a third of a turn, a little over it: hence not half to the last place.
        const RE: f64 = f64::from_bits(0xbfe0_0000_0000_0002);
        const IM: f64 = f64::from_bits(0x3feb_b67a_e858_4caa);
        match k {
            0 => Self::ONE,
            1 => Self { re: RE, im: -IM },
            _ => Self { re: RE, im: IM },
        }
    }

    /// The complex conjugate, `re − j·im`.
    #[must_use]
    pub const fn conj(self) -> Self {
        Self { re: self.re, im: -self.im }
    }

    /// The squared magnitude.
    #[must_use]
    pub const fn norm_sqr(self) -> f64 {
        self.re * self.re + self.im * self.im
    }

    /// The magnitude, `√(re² + im²)`, without overflow for large parts.
    #[must_use]
    pub fn abs(self) -> f64 {
        libm::hypot(self.re, self.im)
    }

    /// The angle in radians, in `(−π, π]`.
    #[must_use]
    pub fn arg(self) -> f64 {
        libm::atan2(self.im, self.re)
    }

    /// `true` if both parts are finite.
    #[must_use]
    pub const fn is_finite(self) -> bool {
        self.re.is_finite() && self.im.is_finite()
    }

    /// Scales by a real factor.
    #[must_use]
    pub const fn scale(self, k: f64) -> Self {
        Self { re: self.re * k, im: self.im * k }
    }
}

impl Add for Complex {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self { re: self.re + o.re, im: self.im + o.im }
    }
}

impl Sub for Complex {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self { re: self.re - o.re, im: self.im - o.im }
    }
}

impl Mul for Complex {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self { re: self.re * o.re - self.im * o.im, im: self.re * o.im + self.im * o.re }
    }
}

impl Div for Complex {
    type Output = Self;
    /// Smith's algorithm (Smith 1962, *Comm. ACM* 5(8)), which avoids overflow in the denominator.
    fn div(self, o: Self) -> Self {
        if o.re.abs() >= o.im.abs() {
            let r = o.im / o.re;
            let d = o.re + o.im * r;
            Self { re: (self.re + self.im * r) / d, im: (self.im - self.re * r) / d }
        } else {
            let r = o.re / o.im;
            let d = o.re * r + o.im;
            Self { re: (self.re * r + self.im) / d, im: (self.im * r - self.re) / d }
        }
    }
}

impl Neg for Complex {
    type Output = Self;
    fn neg(self) -> Self {
        Self { re: -self.re, im: -self.im }
    }
}

impl AddAssign for Complex {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

impl SubAssign for Complex {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

#[cfg(test)]
mod tests {
    use super::Complex;

    /// The three phases' constants are what the angles' own sines give, to the bit.
    #[test]
    fn a_third_of_a_turn_is_the_sines_own() {
        let third = 2.0 * core::f64::consts::FRAC_PI_3;
        for (k, angle) in [0.0, -third, third].into_iter().enumerate() {
            let (kept, made) = (Complex::third(k), Complex::polar(1.0, angle));
            assert_eq!((kept.re.to_bits(), kept.im.to_bits()), (made.re.to_bits(), made.im.to_bits()), "phase {k}");
        }
    }
}
