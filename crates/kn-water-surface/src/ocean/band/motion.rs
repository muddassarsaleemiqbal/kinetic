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
use rayon::prelude::*;

use super::{Band, count, wave};

/// What a band's surface does at one cell of its grid, its fields beside each other, as a point on the sea asks for them together.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cell {
    /// Horizontal displacement along x and z, m.
    pub shift: [f64; 2],
    /// Elevation `η`, m.
    pub height: f64,
    /// Vertical velocity `∂η/∂t`, m/s.
    pub rise: f64,
    /// Vertical acceleration `∂²η/∂t²`, m/s².
    pub lift: f64,
    /// Horizontal velocity along x and z, m/s.
    pub flow: [f64; 2],
}

/// One band's surface on its grid at one time, cell `(i, j)` at `(i L / N, j L / N)`, first axis fastest.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// The patch size, m.
    pub size: f64,
    /// The grid's side.
    pub side: usize,
    /// Its cells.
    pub cells: Vec<Cell>,
}

/// Where a transform's real part goes, and its imaginary one.
type Pair = [fn(&mut Cell) -> &mut f64; 2];

/// Where [`Band::frame`]'s transforms go, in their order, two fields to a transform but for the last: a field's spectrum at `−k`
/// is its conjugate at `k`, so `A + iB` comes back as the one in its real part and the other in its imaginary.
const FIELDS: [Pair; 4] = [
    [|c| &mut c.height, |c| &mut c.shift[0]],
    [|c| &mut c.shift[1], |c| &mut c.rise],
    [|c| &mut c.flow[0], |c| &mut c.flow[1]],
    [|c| &mut c.lift, |c| &mut c.lift],
];

impl Band {
    /// The band's surface fields at `t`.
    #[must_use]
    pub fn frame(&self, t: Seconds) -> Frame {
        let n = self.cells;
        let mut spectra: [Vec<Complex>; 4] = core::array::from_fn(|_| Vec::with_capacity(n * n));
        for b in 0..n * n {
            let (own, other) = self.pair(b);
            if own == Complex::ZERO && other == Complex::ZERO {
                spectra.iter_mut().for_each(|s| s.push(Complex::ZERO));
                continue;
            }
            let bin = self.way(b);
            let omega = self.omega.get(b).copied().unwrap_or(0.0);
            let turned = Complex::polar(1.0, omega * t.value());
            let (a, c) = (own * turned, other.conj() * turned.conj());
            let h = a + c;
            let (still, moving) = (h * Complex::J, (c - a).scale(omega));
            let [x, z] = bin.unit.map(|way| way * bin.lift);
            let fields = [
                h + still.scale(x) * Complex::J,
                still.scale(z) + moving,
                moving.scale(x) + moving.scale(z) * Complex::J,
                h.scale(-omega * omega),
            ];
            for (s, f) in spectra.iter_mut().zip(fields) {
                s.push(f);
            }
        }
        let whole = count(n * n);
        spectra.par_iter_mut().for_each(|s| {
            kn_math::fft_grid(s, &[n, n], true);
        });
        let mut cells = vec![Cell::default(); n * n];
        for (spectrum, [real, imaginary]) in spectra.iter().zip(FIELDS) {
            for (cell, c) in cells.iter_mut().zip(spectrum) {
                *imaginary(cell) = c.im * whole;
                *real(cell) = c.re * whole;
            }
        }
        Frame { size: self.size, side: n, cells }
    }

    /// Bin `b`'s own `h₀(k)`, its mirror's `h₀(−k)`, and its direction and depth factor.
    pub(super) fn bin(&self, b: usize) -> (Complex, Complex, Bin) {
        let (own, other) = self.pair(b);
        (own, other, self.way(b))
    }

    /// Bin `b`'s own `h₀(k)` and its mirror's `h₀(−k)`.
    fn pair(&self, b: usize) -> (Complex, Complex) {
        let n = self.cells;
        let (i, j) = (b % n, b / n);
        let mirror = (n - i) % n + n * ((n - j) % n);
        let at = |b: usize| self.amplitude.get(b).copied().unwrap_or(Complex::ZERO);
        (at(b), at(mirror))
    }

    /// Bin `b`'s direction and depth factor.
    fn way(&self, b: usize) -> Bin {
        let n = self.cells;
        let dk = 2.0 * core::f64::consts::PI / self.size;
        let k = match (wave(b % n, n), wave(b / n, n)) {
            (Some(a), Some(c)) => [a * dk, c * dk],
            _ => [0.0; 2],
        };
        Bin::new(k, self.depth)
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
