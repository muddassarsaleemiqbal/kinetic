//! One periodic band of the FFT ocean.

mod motion;

pub use motion::{Cell, Frame};

use kn_math::Complex;
use kn_units::{Meters, RadiansPerMeter, RadiansPerSecond, Seconds};

use super::shore::{Fan, fan};
use super::{Mean, evolve};
use crate::dispersion::{frequency, group_speed};
use crate::spectrum::{SeaState, spreading};
use crate::swell::Swell;

/// The key a swell's own waves are drawn by, where no wind sea has drawn one.
const SWELLS: u64 = 0x5E_11;

/// One band: a periodic `cells × cells` patch `size` across.
#[derive(Clone, Debug, PartialEq)]
pub struct Band {
    size: f64,
    cells: usize,
    /// `h₀` per bin, first axis (world x) fastest.
    amplitude: Vec<Complex>,
    /// `ω` per bin.
    omega: Vec<f64>,
    /// `P Δk²` per bin, the bin's expected share of the variance.
    power: Vec<f64>,
    /// The water's depth, `None` for deep.
    depth: Option<f64>,
    /// The way the sea runs, along x and z.
    heading: [f64; 2],
    /// The ways its energy runs, in equal shares.
    fan: Fan,
}

/// One bin's wave as the renderer's graphics card takes it ([`Band::waves`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wave {
    /// `h₀(k) e^(iωT)` at the base time `T`: the part running along `−k̂`.
    pub along: Complex,
    /// `conj(h₀(−k)) e^(−iωT)`: the part running along `+k̂`.
    pub against: Complex,
    /// `coth(kh) k̂`: the horizontal displacement is `i coth(kh) k̂ h`.
    pub tilt: [f64; 2],
    /// `ω`, rad/s.
    pub omega: f64,
}

impl Band {
    /// Every bin's wave at the base time `base`, first axis fastest, for the renderer to carry on from in f32 (§1.2's
    /// shared contract): `h(k, base + s) = along e^(iωs) + against e^(−iωs)`, whose un-normalised inverse transform is
    /// the surface.
    #[must_use]
    pub fn waves(&self, base: Seconds) -> Vec<Wave> {
        let n = self.cells;
        (0..n * n)
            .map(|b| {
                let (own, other, bin) = self.bin(b);
                let omega = self.omega.get(b).copied().unwrap_or(0.0);
                Wave {
                    along: own * Complex::polar(1.0, omega * base.value()),
                    against: other.conj() * Complex::polar(1.0, -omega * base.value()),
                    tilt: bin.unit.map(|u| u * bin.lift),
                    omega,
                }
            })
            .collect()
    }

    /// The band numbered `index`, keeping wavenumbers in `(keep.0, keep.1]`, its amplitudes keyed by `seed`.
    #[must_use]
    pub fn new(
        seed: u64,
        index: u64,
        size: Meters,
        cells: usize,
        sea: &SeaState,
        depth: Option<Meters>,
        keep: (f64, f64),
    ) -> Self {
        let l = kn_math::det::max(size.value(), 1e-3);
        let n = if cells.is_power_of_two() { cells } else { 1 };
        let dk = 2.0 * core::f64::consts::PI / l;
        let water = depth.map(Meters::value);
        let (sin, cos) = kn_math::det::sin_cos(sea.heading.value());
        let heading = [cos, sin];
        let mut band = Self {
            size: l,
            cells: n,
            amplitude: Vec::new(),
            omega: Vec::new(),
            power: Vec::new(),
            depth: water,
            heading,
            fan: fan(sea.heading.value(), sea.spreading),
        };
        let mut bin = 0_u64;
        for j in 0..n {
            for i in 0..n {
                let (kx, kz) = (wave(i, n).map(|m| m * dk), wave(j, n).map(|m| m * dk));
                let (power, omega) = match (kx, kz) {
                    (Some(kx), Some(kz)) => bin_power(sea, depth, kx, kz, dk, keep),
                    _ => (0.0, 0.0),
                };
                let draw = |c: u64| kn_math::noise::gaussian(seed, index, bin, c);
                let amplitude = Complex::new(draw(0), draw(1)).scale(kn_math::det::sqrt(power / 4.0));
                band.amplitude.push(amplitude);
                band.omega.push(omega);
                band.power.push(power);
                bin += 1;
            }
        }
        band
    }

    /// Lays `swell` over the sea in its bins: each keeps the wave it drew, made as much higher as its share of the two together asks. The patch has few ways
    /// for a long wave to run, so the bins' shares are held to the swell's own variance.
    pub(super) fn cross(&mut self, swell: &Swell) {
        let (n, depth) = (self.cells, self.depth.map(Meters::new));
        let dk = 2.0 * core::f64::consts::PI / self.size;
        let narrow = SeaState { spreading: swell.spreading(), ..swell.storm };
        let laid = |density: &dyn Fn(RadiansPerSecond) -> f64| -> Vec<f64> {
            (0..n * n)
                .map(|b| match (wave(b % n, n), wave(b / n, n)) {
                    (Some(i), Some(j)) => share(&narrow, density, depth, (i * dk, j * dk), dk),
                    _ => 0.0,
                })
                .collect()
        };
        let mut adds = laid(&|w| swell.density(w));
        if adds.iter().sum::<f64>() <= 0.0 {
            // Longer than the patch: it runs as the longest waves that fit there.
            let longest = frequency(RadiansPerMeter::new(1.5 * dk), depth);
            adds = laid(&|w| if w <= longest { 1.0 } else { 0.0 });
        }
        let (whole, wanted) = (adds.iter().sum::<f64>(), swell.variance());
        if whole <= 0.0 || wanted <= 0.0 {
            return;
        }
        let was = self.expected_variance();
        let bins = self.amplitude.iter_mut().zip(&mut self.power).zip(adds);
        for (bin, ((amplitude, power), add)) in (0_u64..).zip(bins) {
            let both = *power + add * wanted / whole;
            // A bin the wind sea leaves empty draws its own wave.
            let draw = |c: u64| kn_math::noise::gaussian(SWELLS, 0, bin, c);
            *amplitude = if *power > 1e-300 {
                amplitude.scale(kn_math::det::sqrt(both / *power))
            } else {
                Complex::new(draw(0), draw(1)).scale(kn_math::det::sqrt(both / 4.0))
            };
            *power = both;
        }
        if wanted > was {
            let (sin, cos) = kn_math::det::sin_cos(swell.storm.heading.value());
            (self.heading, self.fan) = ([cos, sin], fan(swell.storm.heading.value(), swell.spreading()));
        }
    }

    /// A test band holding one wave: bin `bin`'s `h₀` and nothing else.
    #[cfg(test)]
    pub(crate) fn regular(size: f64, cells: usize, depth: Option<f64>, bin: usize, h0: Complex) -> Self {
        let dk = 2.0 * core::f64::consts::PI / size;
        let (i, j) = (bin % cells, bin / cells);
        let mirror = (cells - i) % cells + cells * ((cells - j) % cells);
        let k = match (wave(i, cells), wave(j, cells)) {
            (Some(a), Some(c)) => kn_math::det::hypot(a * dk, c * dk),
            _ => 0.0,
        };
        let omega = frequency(RadiansPerMeter::new(k), depth.map(Meters::new)).value();
        Self {
            size,
            cells,
            amplitude: (0..cells * cells).map(|b| if b == bin { h0 } else { Complex::ZERO }).collect(),
            omega: (0..cells * cells).map(|b| if b == bin || b == mirror { omega } else { 0.0 }).collect(),
            // A wave `2 |h₀|` high above the mean has the variance `2 |h₀|²`.
            power: (0..cells * cells).map(|b| if b == bin { 2.0 * h0.norm_sqr() } else { 0.0 }).collect(),
            depth,
            heading: [-1.0, 0.0],
            fan: [[-1.0, 0.0]; super::shore::RAYS],
        }
    }

    /// The band's patch size.
    #[must_use]
    pub fn size(&self) -> Meters {
        Meters::new(self.size)
    }

    /// The grid's side.
    #[must_use]
    pub fn cells(&self) -> usize {
        self.cells
    }

    /// The band's expected variance, `Σ P Δk²`, m².
    #[must_use]
    pub fn expected_variance(&self) -> f64 {
        self.power.iter().sum()
    }

    /// The band's mean wave: its energy frequency `m₀ / m₋₁`, its variance, the way the sea runs and the depth it was
    /// made for.
    #[must_use]
    pub fn mean(&self) -> Mean {
        let slow: f64 = self.power.iter().zip(&self.omega).filter(|(_, w)| **w > 0.0).map(|(p, w)| p / w).sum();
        let variance = self.expected_variance();
        let omega = if slow > 0.0 { variance / slow } else { 0.0 };
        Mean { omega, variance, heading: self.heading, fan: self.fan, depth: self.depth }
    }

    /// Scales every amplitude (and the expected variance by its square).
    pub fn scale(&mut self, factor: f64) {
        self.amplitude.iter_mut().for_each(|a| *a = a.scale(factor));
        self.power.iter_mut().for_each(|p| *p *= factor * factor);
    }

    /// The spectrum `h(k, t)` at `t`, bin by bin.
    #[must_use]
    pub fn spectrum(&self, t: Seconds) -> Vec<Complex> {
        let n = self.cells;
        (0..n * n)
            .map(|b| {
                let (i, j) = (b % n, b / n);
                let mirror = (n - i) % n + n * ((n - j) % n);
                let own = self.amplitude.get(b).copied().unwrap_or(Complex::ZERO);
                let other = self.amplitude.get(mirror).copied().unwrap_or(Complex::ZERO);
                evolve(own, other, self.omega.get(b).copied().unwrap_or(0.0), t.value())
            })
            .collect()
    }

    /// The surface elevation on the grid at `t`, cell `(i, j)` at `(i L / N, j L / N)`, first axis fastest.
    #[must_use]
    pub fn surface(&self, t: Seconds) -> Vec<f64> {
        let n = self.cells;
        let mut grid = self.spectrum(t);
        kn_math::fft_grid(&mut grid, &[n, n], true);
        let whole = count(n * n);
        grid.iter().map(|c| c.re * whole).collect()
    }
}

/// Bin `i`'s signed wave count on an `n` grid, `None` on the Nyquist row.
pub(super) fn wave(i: usize, n: usize) -> Option<f64> {
    let half = n / 2;
    if n > 1 && i == half {
        None
    } else if i < half || n == 1 {
        Some(count(i))
    } else {
        Some(count(i) - count(n))
    }
}

/// A bin's `(P Δk², ω)` for wavevector `(kx, kz)`, zero outside the kept wavenumbers.
fn bin_power(sea: &SeaState, depth: Option<Meters>, kx: f64, kz: f64, dk: f64, keep: (f64, f64)) -> (f64, f64) {
    let k = kn_math::det::hypot(kx, kz);
    let omega = frequency(RadiansPerMeter::new(k), depth);
    if k <= keep.0 || k > keep.1 || k <= 0.0 {
        return (0.0, omega.value());
    }
    (share(sea, &|w| sea.density(w), depth, (kx, kz), dk), omega.value())
}

/// `P Δk²` for wavevector `(kx, kz)` of a sea with the spectrum `density`, spread as `sea` is.
fn share(
    sea: &SeaState,
    density: &dyn Fn(RadiansPerSecond) -> f64,
    depth: Option<Meters>,
    (kx, kz): (f64, f64),
    dk: f64,
) -> f64 {
    let k = kn_math::det::hypot(kx, kz);
    if k <= 0.0 {
        return 0.0;
    }
    let at = RadiansPerMeter::new(k);
    let (omega, slope) = (frequency(at, depth), group_speed(at, depth).value());
    // `h₀(k) e^(iωt)` runs along `−k̂`, so that is the way its share of the spreading is read.
    let angle = kn_math::det::atan2(-kz, -kx) - sea.heading.value();
    let density = density(RadiansPerSecond::new(omega.value())) * slope * spreading(angle, sea.spreading) / k;
    density * dk * dk
}

/// `n` as a float, exactly below 2⁵³.
pub(crate) fn count(n: usize) -> f64 {
    let n = u64::try_from(n).unwrap_or(u64::MAX);
    f64::from(u32::try_from(n >> 32).unwrap_or(u32::MAX)) * 4_294_967_296.0
        + f64::from(u32::try_from(n & 0xFFFF_FFFF).unwrap_or(0))
}
