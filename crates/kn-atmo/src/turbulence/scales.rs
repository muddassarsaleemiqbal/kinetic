//! Turbulence scale lengths and intensities (§4.1; MIL-F-8785C, 1980, §3.7.2.3, its feet turned to metres:
//! `0.000823 / ft` = `0.0027 / m`).
//!
//! Low down (`z < 305 m`): `L_w = z`, `L_u = L_v = z / (0.177 + 0.0027 z)^1.2`, `σ_w = 0.1 W₂₀`,
//! `σ_u = σ_v = σ_w / (0.177 + 0.0027 z)^0.4`, with `W₂₀` the wind at 6.1 m. From 610 m up every length is 533.4 m and
//! every intensity the weather's `σ_high`. Between, a C¹ Hermite blend of the two.

use kn_units::{Meters, MetersPerSecond};

/// The top of the low-altitude law, 1 000 ft, m.
const LOW_TOP: f64 = 304.8;
/// The bottom of the high-altitude law, 2 000 ft, m.
const HIGH_BOTTOM: f64 = 609.6;
/// The lowest height the low-altitude law is read at, 10 ft, m, so the scales never reach zero.
const LOWEST: f64 = 3.048;
/// The high-altitude scale length, 1 750 ft, m.
const HIGH_LENGTH: f64 = 533.4;

/// The scale lengths and intensities of the three components at a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scales {
    /// Along-wind, across-wind and vertical scale lengths.
    pub length: [Meters; 3],
    /// Along-wind, across-wind and vertical intensities (standard deviations).
    pub sigma: [MetersPerSecond; 3],
}

/// Turbulence's dissipation over `σ_u³ / L_u`: von Kármán's along-wind spectrum, `σ² (2 L / π) (1.339 L Ω)^(−5/3)` at high
/// wave numbers, meets Kolmogorov's `0.53 ε^⅔ Ω^(−5/3)` there (§4.1's spectra).
const DISSIPATES: f64 = 0.634;

impl Scales {
    /// How fast it dissipates, `ε`, m²/s³.
    #[must_use]
    pub fn dissipation(&self) -> f64 {
        let ([length, ..], [sigma, ..]) = (self.length, self.sigma);
        let (l, s) = (length.value(), sigma.value());
        if l > 0.0 { DISSIPATES * s * s * s / l } else { 0.0 }
    }
}

/// The scales at `z_agl` under a 6.1 m wind `w20`, with `high_sigma` the weather's intensity aloft.
#[must_use]
pub fn scales(z_agl: Meters, w20: MetersPerSecond, high_sigma: MetersPerSecond) -> Scales {
    let z = kn_math::det::max(z_agl.value(), LOWEST);
    let (low_l, low_s) = low(kn_math::det::min(z, HIGH_BOTTOM), w20.value());
    let w = blend((z - LOW_TOP) / (HIGH_BOTTOM - LOW_TOP));
    let mix = |a: f64, b: f64| a + (b - a) * w;
    let hs = high_sigma.value();
    Scales {
        length: [0, 1, 2].map(|i| Meters::new(mix(pick(low_l, i), HIGH_LENGTH))),
        sigma: [0, 1, 2].map(|i| MetersPerSecond::new(mix(pick(low_s, i), hs))),
    }
}

/// The low-altitude law's (lengths, intensities).
fn low(z: f64, w20: f64) -> ([f64; 3], [f64; 3]) {
    let base = 0.177 + 0.0027 * z;
    let l_uv = z / kn_math::det::pow(base, 1.2);
    let s_w = 0.1 * kn_math::det::max(w20, 0.0);
    let s_uv = s_w / kn_math::det::pow(base, 0.4);
    ([l_uv, l_uv, z], [s_uv, s_uv, s_w])
}

/// Component `i` of `values`, zero past the end.
fn pick(values: [f64; 3], i: usize) -> f64 {
    values.get(i).copied().unwrap_or(0.0)
}

/// The C¹ Hermite step `3t² − 2t³` on `t` clamped to [0, 1].
fn blend(t: f64) -> f64 {
    let t = kn_math::det::clamp(t, 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}
