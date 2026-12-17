//! Wave spectra (`air-water-hydro.md` §1.1; DNV-RP-C205, 2019, §3.5).
//!
//! - **Pierson–Moskowitz** (Pierson and Moskowitz, J. Geophys. Res. 69, 1964), a fully developed sea:
//!   `S(ω) = α g² ω⁻⁵ e^(−1.25 (ω_p/ω)⁴)`, `α` = 0.0081, `ω_p = 0.877 g / U₁₉.₅`; its variance is
//!   `m₀ = α g² / (5 ω_p⁴)`.
//! - **JONSWAP** (Hasselmann et al., Dtsch. Hydrogr. Z. A8 (12), 1973), a fetch-limited sea: the same shape times
//!   the peak enhancement `γ^exp(−(ω − ω_p)² / 2σ²ω_p²)`, `σ` = 0.07 below the peak and 0.09 above, with
//!   `α = 0.076 (g F / U₁₀²)^(−0.22)` and `ω_p = 22 (g² / U₁₀ F)^(1/3)`.
//! - **Spreading** (Longuet-Higgins, Cartwright and Smith 1963; Hasselmann et al. 1980): `D(θ) = C_s cos^(2s)(θ/2)`,
//!   `C_s = Γ(s + 1) / (2 √π Γ(s + ½))`, so it integrates to one over a turn.

use kn_units::{Meters, MetersPerSecond, Radians, RadiansPerSecond};

use crate::dispersion::GRAVITY;

/// Phillips' constant for a fully developed sea.
const ALPHA_PM: f64 = 0.0081;
/// The spectra's exponential's constant.
const BETA: f64 = 1.25;

/// A wind sea: the wind over it, the fetch it has blown over, the JONSWAP peakedness, the spreading exponent and the
/// heading the waves travel toward (from world x toward world z).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeaState {
    /// The 10 m wind, `U₁₀`.
    pub wind: MetersPerSecond,
    /// The fetch, `F`.
    pub fetch: Meters,
    /// The peak enhancement `γ`: 3.3 a mean JONSWAP sea, 1 a Pierson–Moskowitz-shaped one.
    pub peakedness: f64,
    /// The spreading exponent `s` of `cos^(2s)(θ/2)`: larger is narrower.
    pub spreading: f64,
    /// The mean heading the waves travel toward.
    pub heading: Radians,
}

impl SeaState {
    /// `U₁₀` and `F`, held off zero.
    fn wind_and_fetch(&self) -> (f64, f64) {
        (kn_math::det::max(self.wind.value(), 0.1), kn_math::det::max(self.fetch.value(), 1.0))
    }

    /// The peak frequency, `ω_p = 22 (g² / U₁₀ F)^(1/3)`.
    #[must_use]
    pub fn peak(&self) -> RadiansPerSecond {
        let (u, f) = self.wind_and_fetch();
        RadiansPerSecond::new(22.0 * kn_math::det::pow(GRAVITY * GRAVITY / (u * f), 1.0 / 3.0))
    }

    /// The JONSWAP scale `α = 0.076 (g F / U₁₀²)^(−0.22)`.
    #[must_use]
    pub fn alpha(&self) -> f64 {
        let (u, f) = self.wind_and_fetch();
        0.076 * kn_math::det::pow(GRAVITY * f / (u * u), -0.22)
    }

    /// The JONSWAP spectral density at `omega`, m²·s.
    #[must_use]
    pub fn density(&self, omega: RadiansPerSecond) -> f64 {
        let (w, wp) = (omega.value(), self.peak().value());
        if w <= 0.0 {
            return 0.0;
        }
        let sigma = if w <= wp { 0.07 } else { 0.09 };
        let r = (w - wp) / (sigma * wp);
        let enhance = kn_math::det::pow(kn_math::det::max(self.peakedness, 1.0), kn_math::det::exp(-0.5 * r * r));
        shape(self.alpha(), w, wp) * enhance
    }
}

/// `α g² ω⁻⁵ e^(−1.25 (ω_p/ω)⁴)`.
fn shape(alpha: f64, w: f64, wp: f64) -> f64 {
    let q = wp / w;
    alpha * GRAVITY * GRAVITY / kn_math::det::pow(w, 5.0) * kn_math::det::exp(-BETA * q * q * q * q)
}

/// The Pierson–Moskowitz peak frequency for a 19.5 m wind, `0.877 g / U₁₉.₅`.
#[must_use]
pub fn pierson_moskowitz_peak(wind: MetersPerSecond) -> RadiansPerSecond {
    RadiansPerSecond::new(0.877 * GRAVITY / kn_math::det::max(wind.value(), 0.1))
}

/// The Pierson–Moskowitz spectral density at `omega` for peak `peak`, m²·s.
#[must_use]
pub fn pierson_moskowitz(omega: RadiansPerSecond, peak: RadiansPerSecond) -> f64 {
    if omega.value() <= 0.0 { 0.0 } else { shape(ALPHA_PM, omega.value(), peak.value()) }
}

/// The spreading `C_s cos^(2s)(θ/2)` at `angle` off the mean heading, per radian.
#[must_use]
pub fn spreading(angle: f64, s: f64) -> f64 {
    let s = kn_math::det::max(s, 0.0);
    let c =
        libm::exp(libm::lgamma(s + 1.0) - libm::lgamma(s + 0.5)) / (2.0 * kn_math::det::sqrt(core::f64::consts::PI));
    c * kn_math::det::pow(kn_math::det::cos(0.5 * angle).abs(), 2.0 * s)
}

#[cfg(test)]
pub(crate) mod tests;
