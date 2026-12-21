//! One second-order digital filter section.

use kn_math::{Complex, det};

/// A biquad `H(z) = (b0 + b1 z⁻¹ + b2 z⁻²) / (1 + a1 z⁻¹ + a2 z⁻²)` with its two state values, run in transposed
/// direct form II.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

impl Biquad {
    /// The section that passes its input unchanged.
    pub const IDENTITY: Self = Self { b: [1.0, 0.0, 0.0], a: [0.0, 0.0], z: [0.0, 0.0] };

    /// The bilinear transform of the analogue section `(n2 s² + n1 s + n0) / (d2 s² + d1 s + d0)` at `rate` Hz,
    /// pre-warped so the digital response equals the analogue one exactly at `warp` Hz: `s = K (1 − z⁻¹)/(1 + z⁻¹)`
    /// with `K = ω_w / tan(ω_w / 2 f_s)`.
    #[must_use]
    pub fn bilinear(numerator: [f64; 3], denominator: [f64; 3], warp: f64, rate: f64) -> Self {
        let w = 2.0 * core::f64::consts::PI * warp;
        let k = w / det::tan(w / (2.0 * rate));
        let [n2, n1, n0] = numerator;
        let [d2, d1, d0] = denominator;
        let kk = k * k;
        let a0 = d2 * kk + d1 * k + d0;
        let inv = if a0 == 0.0 { 0.0 } else { 1.0 / a0 };
        Self {
            b: [(n2 * kk + n1 * k + n0) * inv, 2.0 * (n0 - n2 * kk) * inv, (n2 * kk - n1 * k + n0) * inv],
            a: [2.0 * (d0 - d2 * kk) * inv, (d2 * kk - d1 * k + d0) * inv],
            z: [0.0, 0.0],
        }
    }

    /// A high shelf of `gain_db` above `corner` Hz with shelf slope `slope`, at `rate` Hz (R. Bristow-Johnson,
    /// "Cookbook formulae for audio EQ biquad filter coefficients", the W3C Audio EQ Cookbook).
    #[must_use]
    pub fn high_shelf(corner: f64, gain_db: f64, slope: f64, rate: f64) -> Self {
        let a = det::pow(10.0, gain_db / 40.0);
        let w0 = 2.0 * core::f64::consts::PI * corner / rate;
        let (s, c) = det::sin_cos(w0);
        let alpha = s / 2.0 * det::sqrt((a + 1.0 / a) * (1.0 / slope - 1.0) + 2.0);
        let ra = 2.0 * det::sqrt(a) * alpha;
        let a0 = (a + 1.0) - (a - 1.0) * c + ra;
        let inv = 1.0 / a0;
        Self {
            b: [
                a * ((a + 1.0) + (a - 1.0) * c + ra) * inv,
                -2.0 * a * ((a - 1.0) + (a + 1.0) * c) * inv,
                a * ((a + 1.0) + (a - 1.0) * c - ra) * inv,
            ],
            a: [2.0 * ((a - 1.0) - (a + 1.0) * c) * inv, ((a + 1.0) - (a - 1.0) * c - ra) * inv],
            z: [0.0, 0.0],
        }
    }

    /// Filters one sample.
    pub fn run(&mut self, x: f64) -> f64 {
        let [b0, b1, b2] = self.b;
        let [a1, a2] = self.a;
        let y = b0 * x + self.z[0];
        self.z = [b1 * x - a1 * y + self.z[1], b2 * x - a2 * y];
        y
    }

    /// The section's complex response at `frequency` Hz, sampled at `rate` Hz.
    #[must_use]
    pub fn response(&self, frequency: f64, rate: f64) -> Complex {
        let (s, c) = det::sin_cos(2.0 * core::f64::consts::PI * frequency / rate);
        let z1 = Complex::new(c, -s);
        let z2 = z1 * z1;
        let [b0, b1, b2] = self.b;
        let [a1, a2] = self.a;
        let num = Complex::real(b0) + z1 * Complex::real(b1) + z2 * Complex::real(b2);
        let den = Complex::ONE + z1 * Complex::real(a1) + z2 * Complex::real(a2);
        num / den
    }

    /// The state cleared.
    pub fn reset(&mut self) {
        self.z = [0.0, 0.0];
    }
}
