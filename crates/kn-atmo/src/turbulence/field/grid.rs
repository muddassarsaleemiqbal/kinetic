//! One periodic box of the frozen field: synthesis by inverse FFT of `k × ξ` (divergence-free; Mann 1998 §3) and
//! trilinear lookup.

use kn_math::Complex;

use super::spectrum::von_karman;

/// A periodic box of `cells` cells of `step` metres, three velocity components, first axis fastest.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Grid {
    cells: [usize; 3],
    step: f64,
    velocity: [Vec<f64>; 3],
}

impl Grid {
    /// The box numbered `index` for `seed`, integral scale `l`, keeping wavenumbers in `[keep.0, keep.1)`.
    pub(super) fn new(seed: u64, index: u64, cells: [usize; 3], step: f64, l: f64, keep: (f64, f64)) -> Self {
        let cells = cells.map(|n| if n.is_power_of_two() { n } else { 1 });
        let [n0, n1, n2] = cells;
        let total = n0 * n1 * n2;
        let span = |n: usize| 2.0 * core::f64::consts::PI / (count(n) * step);
        let dk3 = span(n0) * span(n1) * span(n2);
        let mut spectra: [Vec<Complex>; 3] = core::array::from_fn(|_| Vec::with_capacity(total));
        for bin in 0..total {
            let (i0, i1, i2) = (bin % n0, (bin / n0) % n1, bin / (n0 * n1));
            let k = [(i0, n0), (i1, n1), (i2, n2)].map(|(i, n)| wave(i, n).map(|m| m * span(n)));
            let plan = Plan { seed, index, step, l, dk3, keep };
            let mode = match k {
                [Some(a), Some(b), Some(c)] => plan.mode(u64::try_from(bin).unwrap_or(0), [a, b, c]),
                _ => [Complex::ZERO; 3],
            };
            for (s, m) in spectra.iter_mut().zip(mode) {
                s.push(m);
            }
        }
        let whole = count(total) * core::f64::consts::SQRT_2;
        let velocity = spectra.map(|mut s| {
            kn_math::fft_grid(&mut s, &cells, true);
            s.iter().map(|c| c.re * whole).collect()
        });
        Self { cells, step, velocity }
    }

    /// The velocity at `p` (box axes, metres) by trilinear lookup, wrapping periodically.
    pub(super) fn sample(&self, p: [f64; 3]) -> [f64; 3] {
        let mut low = [0_usize; 3];
        let mut frac = [0.0; 3];
        for (a, (&x, &n)) in p.iter().zip(&self.cells).enumerate() {
            let g = x / self.step;
            let floor = libm::floor(g);
            let nf = count(n);
            if let (Some(l), Some(f)) = (low.get_mut(a), frac.get_mut(a)) {
                *l = index(floor - nf * libm::floor(floor / nf)).unwrap_or(0) % n.max(1);
                *f = g - floor;
            }
        }
        let [n0, n1, n2] = self.cells;
        let mut out = [0.0; 3];
        for corner in 0..8_usize {
            let bit = |a: usize| (corner >> a) & 1;
            let at = |a: usize, n: usize| (low.get(a).copied().unwrap_or(0) + bit(a)) % n.max(1);
            let weight: f64 = (0..3)
                .map(|a| {
                    let f = frac.get(a).copied().unwrap_or(0.0);
                    if bit(a) == 1 { f } else { 1.0 - f }
                })
                .product();
            let cell = at(0, n0) + n0 * (at(1, n1) + n1 * at(2, n2));
            for (o, v) in out.iter_mut().zip(&self.velocity) {
                *o += weight * v.get(cell).copied().unwrap_or(0.0);
            }
        }
        out
    }
}

/// What one bin's mode needs besides its number and wavevector.
struct Plan {
    seed: u64,
    index: u64,
    step: f64,
    l: f64,
    dk3: f64,
    keep: (f64, f64),
}

impl Plan {
    /// Bin `bin`'s `û = A (k × ξ)`, with `A² = E(k) Δk³ / (4π k⁴)` divided by trilinear lookup's kept power and `ξ`
    /// three unit complex Gaussians keyed by `(seed, index, bin)`; zero outside `keep`.
    fn mode(&self, bin: u64, k: [f64; 3]) -> [Complex; 3] {
        let [kx, ky, kz] = k;
        let k2 = kx * kx + ky * ky + kz * kz;
        let kk = kn_math::det::sqrt(k2);
        if k2 <= 0.0 || kk < self.keep.0 || kk >= self.keep.1 {
            return [Complex::ZERO; 3];
        }
        let kept: f64 = k.iter().map(|&ki| (2.0 + kn_math::det::cos(ki * self.step)) / 3.0).product();
        let power = von_karman(kk, self.l) * self.dk3 / (4.0 * core::f64::consts::PI * k2 * k2 * kept);
        let amp = kn_math::det::sqrt(power);
        let draw = |c: u64| kn_math::noise::gaussian(self.seed, self.index, bin, c) * core::f64::consts::FRAC_1_SQRT_2;
        let [a, b, c] = [0, 2, 4].map(|c| Complex::new(draw(c), draw(c + 1)));
        [
            (b.scale(-kz) + c.scale(ky)).scale(amp),
            (c.scale(-kx) + a.scale(kz)).scale(amp),
            (a.scale(-ky) + b.scale(kx)).scale(amp),
        ]
    }
}

/// Bin `i`'s signed wave count on an `n` grid, `None` on the Nyquist plane.
fn wave(i: usize, n: usize) -> Option<f64> {
    let half = n / 2;
    if n > 1 && i == half {
        None
    } else if i < half || n == 1 {
        Some(count(i))
    } else {
        Some(count(i) - count(n))
    }
}

/// A whole number below 2⁵² as an index: added to 2⁵², its value is its mantissa's bits.
fn index(x: f64) -> Option<usize> {
    const TWO52: f64 = 4_503_599_627_370_496.0;
    if x.is_nan() || !(0.0..TWO52).contains(&x) {
        return None;
    }
    usize::try_from((x + TWO52).to_bits() - TWO52.to_bits()).ok()
}

/// `n` as a float, exactly below 2⁵³.
fn count(n: usize) -> f64 {
    let n = u64::try_from(n).unwrap_or(u64::MAX);
    f64::from(u32::try_from(n >> 32).unwrap_or(u32::MAX)) * 4_294_967_296.0
        + f64::from(u32::try_from(n & 0xFFFF_FFFF).unwrap_or(0))
}
