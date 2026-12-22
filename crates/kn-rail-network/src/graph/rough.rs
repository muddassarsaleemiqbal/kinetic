//! Track that has settled out of true (`rail.md` §6.1): how far each rail lies off its line, by the track's class.
//!
//! A track's profile (the height of its middle), its cross-level (one rail over the other) and its line (its middle to the
//! side) wander at every wavelength, the long ones most. Over the angular wavenumber `Ω` their one-sided spectra are the
//! Federal Railroad Administration's forms (Klinger et al., *Guideway–Vehicle Cost Reduction*, US DOT, 1976, as set out
//! in *Railway Engineering Science*, 2024, DOI 10.1007/s40534-024-00367-z):
//!
//! ```text
//! profile, line:  S(Ω) =   k A Ω_c² / (Ω² (Ω² + Ω_c²))
//! cross-level:    S(Ω) = 4 k A Ω_c² / ((Ω² + Ω_c²) (Ω² + Ω_s²)),     k = 0.25
//! ```
//!
//! `Ω_c` and `Ω_s` are the breaks FRA's survey found in every class alike, 25 and 140 ft for the profile and the
//! cross-level and 18 ft for the line (Hamid, Rasmussen, Baluja and Yang, *Analytical Descriptions of Track Geometry
//! Variations*, FRA/ORD-83/03.1, 1983, Table 2-4). `A` is 0.0339 cm² rad/m on class 6 (Garg and Dukkipati, *Dynamics of
//! Railway Vehicle Systems*, 1984) and grows by `10^(1/4)` with each class below it, the survey's own measure of the
//! profile (its Fig. 2-6). The line is given the profile's `A`, a choice of this design.
//!
//! The rails' own lie is a sum of waves drawn from those spectra, each at a phase of its own from the seed, so an edge
//! lies the same wherever and however often it is read.

use core::f64::consts::TAU;

use kn_units::Meters;
use libm::{cos, exp, log, pow, sqrt};
use serde::{Deserialize, Serialize};

use super::network::{EdgeId, Side};

/// `k` of the spectra.
const SHARE: f64 = 0.25;
/// Class 6's `A`, m² rad/m.
const SIX: f64 = 0.0339e-4;
/// A foot, m.
const FOOT: f64 = 0.3048;
/// The waves summed in each spectrum, shared evenly over the logarithm of their lengths.
const WAVES: u32 = 24;
/// The longest and shortest waves, m: a rail bends over anything shorter, and a longer one is a grade or a curve.
const LONGEST: f64 = 120.0;
const SHORTEST: f64 = 3.0;
/// The run over which the lie dies away at an edge's ends, m, so that edges meet true.
const ENDS: f64 = 10.0;

/// How rough an edge's track lies.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Roughness {
    /// `A` of the spectra, m² rad/m.
    pub amplitude: f64,
    /// Draws the waves' phases.
    pub seed: u64,
}

/// How a rail lies off its line at a place.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lie {
    /// How far below it.
    pub down: Meters,
    /// How far to the track's lateral.
    pub aside: Meters,
}

impl Roughness {
    /// Track of FRA `class`, 1 the worst freight track to 6 the best passenger track of its survey; held to those.
    #[must_use]
    pub fn class(class: u8, seed: u64) -> Self {
        Self { amplitude: SIX * pow(10.0, 0.25 * (6.0 - f64::from(class.clamp(1, 6)))), seed }
    }

    /// How `side`'s rail lies at `station` of an edge `length` long.
    #[must_use]
    pub fn lie(&self, side: Side, station: Meters, length: Meters) -> Lie {
        let (s, l) = (station.value(), length.value());
        let end = (s.min(l - s) / ENDS).clamp(0.0, 1.0);
        // Rises from nothing and flattens out with no corner.
        let ease = end * end * (3.0 - 2.0 * end);
        if ease <= 0.0 || !self.amplitude.is_finite() || self.amplitude <= 0.0 {
            return Lie::default();
        }
        let surface = TAU / (25.0 * FOOT);
        let slow = TAU / (140.0 * FOOT);
        let line = TAU / (18.0 * FOOT);
        let ka = SHARE * self.amplitude;
        let wander = |c: f64| move |w: f64| ka * c * c / (w * w * (w * w + c * c));
        let cross = |w: f64| 4.0 * ka * surface * surface / ((w * w + surface * surface) * (w * w + slow * slow));
        let half = match side {
            Side::Inner => 0.5,
            Side::Outer => -0.5,
        };
        let down = self.sum(0, s, wander(surface)) + half * self.sum(1, s, cross);
        Lie { down: Meters::new(ease * down), aside: Meters::new(ease * self.sum(2, s, wander(line))) }
    }

    /// The waves of `spectrum` at `s`, the `which`th of this track's three.
    fn sum(&self, which: u64, s: f64, spectrum: impl Fn(f64) -> f64) -> f64 {
        let (lo, hi) = (log(TAU / LONGEST), log(TAU / SHORTEST));
        let part = (hi - lo) / f64::from(WAVES);
        (0..WAVES)
            .map(|k| {
                let at = lo + part * f64::from(k);
                let (from, to) = (exp(at), exp(at + part));
                let draw = |n: u64| unit(self.seed ^ (which << 40) ^ (u64::from(k) << 8) ^ n);
                // Somewhere in its band, so that no two spectra's waves keep step.
                let w = exp(at + part * draw(1));
                sqrt(2.0 * spectrum(sqrt(from * to)) * (to - from)) * cos(w * s + TAU * draw(2))
            })
            .sum()
    }
}

/// A number from nothing to one drawn by `key` (Steele, Lea and Flood, "Fast splittable pseudorandom number
/// generators", OOPSLA 2014: SplitMix64's output step).
fn unit(key: u64) -> f64 {
    let mut z = key.wrapping_add(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^= z >> 31;
    u32::try_from(z >> 32).map_or(0.0, |n| f64::from(n) / 4_294_967_296.0)
}

/// An edge and its roughness.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(super) struct Rough {
    pub edge: EdgeId,
    pub roughness: Roughness,
}
