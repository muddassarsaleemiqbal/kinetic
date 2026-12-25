//! The deterministic FFT ocean (`air-water-hydro.md` §1.2; Tessendorf, "Simulating ocean water", SIGGRAPH course
//! notes, 2001).
//!
//! Each band is a periodic `N × N` patch `L` across. Its amplitudes are drawn once from the sea state with
//! [`kn_math::noise`], keyed by `(world seed, band, bin, channel)`, so any machine, and the renderer's GPU, derive the
//! same ones: `h₀(k) = (ξ₁ + iξ₂) √(P(k) Δk² / 4)` with `P(k) = S(ω(k)) (dω/dk) D(θ) / k` the spectrum per unit
//! wavevector area (`S(k, θ) dk dθ` over `k dk dθ`). At time `t` the surface is
//! `η(x) = Σ_k h(k, t) e^(i k·x)`, `h(k, t) = h₀(k) e^(iωt) + conj(h₀(−k)) e^(−iωt)`, which is real and whose expected
//! variance is `Σ P Δk²`, the band's share of `m₀`. Time is the simulation's, never the wall clock.
//!
//! The two bands of §1.2 split the wavenumbers at `π/4 rad/m` (8 m waves): the swell patch keeps those below, the chop
//! patch those above, so no wave is counted twice. The Nyquist row and column are left empty. In water `h` deep the
//! sea's significant height `4 √m₀` is held to McCowan's breaking limit `0.78 h` (McCowan, "On the highest wave of
//! permanent type", Phil. Mag. 38, 1894) by scaling every amplitude alike. Over a bed that shelves from there the waves
//! shoal, break and pile up the water point by point ([`OceanFrame::over`]).

mod band;
mod frame;
mod shoal;
mod shore;

pub use band::{Band, Frame, Wave};
pub use frame::{OceanFrame, Reader, Surface};
pub use shoal::Mean;
pub use shore::{Bed, Fan};

use kn_math::Complex;
use kn_units::{Meters, Seconds};

use crate::spectrum::SeaState;
use crate::swell::Swell;

/// The swell band's patch size and the chop band's, m (§1.2).
const SIZES: [f64; 2] = [256.0, 32.0];
/// The grid's side for both bands on the simulation's side (§1.2).
const CELLS: usize = 64;
/// The wavenumber the bands split at, rad/m: 8 m waves.
pub const SPLIT: f64 = core::f64::consts::FRAC_PI_4;
/// The breaking limit on wave height as a share of depth (McCowan 1894).
pub const BREAKING: f64 = 0.78;

/// The ocean's two bands at one place.
#[derive(Clone, Debug, PartialEq)]
pub struct Ocean {
    /// The swell band (256 m) and the chop band (32 m).
    pub bands: [Band; 2],
}

impl Ocean {
    /// The ocean for `sea` in water `depth` deep (`None`: deep), its amplitudes keyed by `seed`.
    #[must_use]
    pub fn new(seed: u64, sea: &SeaState, depth: Option<Meters>) -> Self {
        Self::crossed(seed, sea, None, depth)
    }

    /// The same with a far storm's `swell` under the wind's own sea.
    #[must_use]
    pub fn crossed(seed: u64, sea: &SeaState, swell: Option<&Swell>, depth: Option<Meters>) -> Self {
        let [long, short] = SIZES;
        let mut bands = [
            Band::new(seed, 0, Meters::new(long), CELLS, sea, depth, (0.0, SPLIT)),
            Band::new(seed, 1, Meters::new(short), CELLS, sea, depth, (SPLIT, f64::INFINITY)),
        ];
        if let (Some(swell), [long, _]) = (swell, &mut bands) {
            // Its short waves are the first the storm's own sea loses: the long band has all that is left of it.
            long.cross(swell);
        }
        if let Some(h) = depth {
            let height = 4.0 * kn_math::det::sqrt(bands.iter().map(Band::expected_variance).sum::<f64>());
            let limit = BREAKING * kn_math::det::max(h.value(), 0.0);
            if height > limit && height > 0.0 {
                bands.iter_mut().for_each(|b| b.scale(limit / height));
            }
        }
        Self { bands }
    }

    /// The sea's significant wave height, `4 √m₀` over both bands' expected variance.
    #[must_use]
    pub fn significant_height(&self) -> Meters {
        Meters::new(4.0 * kn_math::det::sqrt(self.bands.iter().map(Band::expected_variance).sum::<f64>()))
    }

    /// Both bands' surface fields at `t`.
    #[must_use]
    pub fn frame(&self, t: Seconds) -> OceanFrame {
        let means = self.bands.each_ref().map(Band::mean);
        let [swell, chop] = &self.bands;
        let (swell, chop) = rayon::join(|| swell.frame(t), || chop.frame(t));
        OceanFrame { bands: [swell, chop], means, breaking: shoal::breaking_depth(&means) }
    }

    /// Each band's surface grid at `t`.
    #[must_use]
    pub fn surface(&self, t: Seconds) -> [Vec<f64>; 2] {
        self.bands.each_ref().map(|b| b.surface(t))
    }
}

/// One bin's `h(k, t)` from its own and its mirror's `h₀` and its frequency.
fn evolve(own: Complex, mirror: Complex, omega: f64, t: f64) -> Complex {
    own * Complex::polar(1.0, omega * t) + mirror.conj() * Complex::polar(1.0, -omega * t)
}

#[cfg(test)]
mod tests;
