//! The band's surface motion at a time: seven fields from seven inverse transforms (§1.2), all from linear (Airy)
//! wave theory at depth `h` (Dean and Dalrymple 1991 §4.4; Tessendorf 2001 §4.4 for the horizontal displacement).
//!
//! Each bin's `h(k, t) = A + B` is a wave `A = h₀(k) e^(iωt)` running along `−k̂` and `B = conj(h₀(−k)) e^(−iωt)`
//! running along `+k̂`. At the surface a wave `a cos θ` running along `d̂` moves the water `ω a coth(kh) cos θ d̂`
//! sideways and `∂η/∂t` up, so per bin: `∂h/∂t = iω (A − B)`, `∂²h/∂t² = −ω² h`, horizontal velocity
//! `U = ω coth(kh) k̂ (B − A)` and the horizontal (Gerstner) displacement `D = i coth(kh) k̂ h`, whose time derivative
//! is `U`. In deep water `coth(kh) = 1`.

use kn_math::Complex;
use kn_units::Seconds;

use super::{Band, count, wave};

/// One band's surface fields on its grid at one time, cell `(i, j)` at `(i L / N, j L / N)`, first axis fastest.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// The patch size, m.
    pub size: f64,
    /// The grid's side.
    pub cells: usize,
    /// Elevation `η`, m.
    pub height: Vec<f64>,
    /// Horizontal displacement along x and z, m.
    pub shift: [Vec<f64>; 2],
    /// Vertical velocity `∂η/∂t`, m/s.
    pub rise: Vec<f64>,
    /// Horizontal velocity along x and z, m/s.
    pub flow: [Vec<f64>; 2],
    /// Vertical acceleration `∂²η/∂t²`, m/s².
    pub lift: Vec<f64>,
}

impl Band {
    /// The band's surface fields at `t`.
    #[must_use]
    pub fn frame(&self, t: Seconds) -> Frame {
        let n = self.cells;
        let mut spectra: [Vec<Complex>; 7] = core::array::from_fn(|_| Vec::with_capacity(n * n));
        for b in 0..n * n {
            let (own, other, bin) = self.bin(b);
            let omega = self.omega.get(b).copied().unwrap_or(0.0);
            let a = own * Complex::polar(1.0, omega * t.value());
            let c = other.conj() * Complex::polar(1.0, -omega * t.value());
            let h = a + c;
            let fields = [
                h,
                (h * Complex::J).scale(bin.lift * bin.unit[0]),
                (h * Complex::J).scale(bin.lift * bin.unit[1]),
                ((a - c) * Complex::J).scale(omega),
                (c - a).scale(omega * bin.lift * bin.unit[0]),
                (c - a).scale(omega * bin.lift * bin.unit[1]),
                h.scale(-omega * omega),
            ];
            for (s, f) in spectra.iter_mut().zip(fields) {
                s.push(f);
            }
        }
        let whole = count(n * n);
        let [height, sx, sz, rise, fx, fz, lift] = spectra.map(|mut s| {
            kn_math::fft_grid(&mut s, &[n, n], true);
            s.iter().map(|c| c.re * whole).collect::<Vec<f64>>()
        });
        Frame { size: self.size, cells: n, height, shift: [sx, sz], rise, flow: [fx, fz], lift }
    }

    /// Bin `b`'s own `h₀(k)`, its mirror's `h₀(−k)`, and its direction and depth factor.
    pub(super) fn bin(&self, b: usize) -> (Complex, Complex, Bin) {
        let n = self.cells;
        let dk = 2.0 * core::f64::consts::PI / self.size;
        let (i, j) = (b % n, b / n);
        let mirror = (n - i) % n + n * ((n - j) % n);
        let own = self.amplitude.get(b).copied().unwrap_or(Complex::ZERO);
        let other = self.amplitude.get(mirror).copied().unwrap_or(Complex::ZERO);
        let k = match (wave(i, n), wave(j, n)) {
            (Some(a), Some(c)) => [a * dk, c * dk],
            _ => [0.0; 2],
        };
        (own, other, Bin::new(k, self.depth))
    }
}

/// A bin's direction and depth factor.
pub(super) struct Bin {
    /// `k̂`, zero for the mean.
    pub(super) unit: [f64; 2],
    /// `coth(kh)`, 1 in deep water, 0 for the mean.
    pub(super) lift: f64,
}

impl Bin {
    fn new([kx, kz]: [f64; 2], depth: Option<f64>) -> Self {
        let k = kn_math::det::hypot(kx, kz);
        if k <= 0.0 {
            return Self { unit: [0.0; 2], lift: 0.0 };
        }
        let lift = match depth {
            Some(h) if h > 0.0 => 1.0 / kn_math::det::tanh(k * h),
            _ => 1.0,
        };
        Self { unit: [kx / k, kz / k], lift }
    }
}

#[cfg(test)]
mod tests;
