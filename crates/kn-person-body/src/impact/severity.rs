//! Impact severity from the normal impact speed and the surface pair.
//!
//! A head meeting a surface that behaves as a linear spring stops in a half-sine pulse `a = v ω sin ω t` of duration
//! `π / ω`, whatever its speed, so its HIC grows as `v^2.5` and its peak as `v` (a check of `prevalidate-person.md`
//! §2.5's table, whose three speeds keep that ratio). Each pair is one HIC at the reference speed, 5.4 m/s (a 1.49 m
//! head drop); its contact frequency `ω` follows from it, and from `ω` the peak g and the pulse's length. The
//! reference values are the research's, to be calibrated against ASTM F1292 / EN 1177 drop data: estimates
//! (`docs/decisions.md` §340).

use kn_math::det;
use kn_units::{MetersPerSecond, Seconds};

use super::hic::{HALF_SINE, HALF_SINE_SPAN, WINDOW};

/// Standard gravity, m/s² (ISO 80000-3).
const G: f64 = 9.806_65;
/// The reference impact speed, m/s.
const REFERENCE_SPEED: f64 = 5.4;

/// The surface a head (or another segment) strikes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfacePair {
    /// Steel or concrete.
    SteelOrConcrete,
    /// Compacted soil.
    CompactedSoil,
    /// Turf.
    Turf,
    /// Mud or snow.
    MudOrSnow,
}

impl SurfacePair {
    /// `HIC₁₅` at the reference speed, 5.4 m/s (`prevalidate-person.md` §2.5; estimates).
    #[must_use]
    pub const fn reference_hic(self) -> f64 {
        match self {
            Self::SteelOrConcrete => 4162.0,
            Self::CompactedSoil => 1006.0,
            Self::Turf => 355.0,
            Self::MudOrSnow => 106.0,
        }
    }

    /// The contact's angular frequency `ω`, rad/s, that gives the reference HIC.
    #[must_use]
    pub fn frequency(self) -> f64 {
        let v = REFERENCE_SPEED;
        let hic = self.reference_hic();
        // A pulse within the window: HIC = c (π/ω) (vω/g)^2.5 → ω^1.5 = HIC g^2.5 / (c π v^2.5).
        let short = det::pow(hic * det::pow(G / v, 2.5) / (HALF_SINE * core::f64::consts::PI), 2.0 / 3.0);
        // Its best window is the middle [`HALF_SINE_SPAN`] of the pulse; past 15 ms, the window about the peak.
        if HALF_SINE_SPAN * core::f64::consts::PI / short <= WINDOW.value() {
            short
        } else {
            long_pulse_frequency(hic, v)
        }
    }

    /// The severity of a normal impact at `speed`.
    #[must_use]
    pub fn severity(self, speed: MetersPerSecond) -> Severity {
        let v = det::max(speed.value(), 0.0);
        let omega = self.frequency();
        Severity {
            hic15: self.reference_hic() * det::pow(v / REFERENCE_SPEED, 2.5),
            peak_g: v * omega / G,
            duration: Seconds::new(core::f64::consts::PI / omega),
        }
    }
}

/// `ω` for a pulse longer than the window, where the best window is the 15 ms about the peak:
/// `HIC = W [v ω · 2 sin(ω W / 2) / (ω W g)]^2.5`, solved for `ω` by bisection (it rises with `ω`).
fn long_pulse_frequency(hic: f64, v: f64) -> f64 {
    let w = WINDOW.value();
    let at = |omega: f64| w * det::pow(v * 2.0 * det::sin(0.5 * omega * w) / (w * G), 2.5);
    let (mut lo, mut hi) = (1e-3, core::f64::consts::PI / w);
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if at(mid) < hic {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// How severe an impact was.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Severity {
    /// `HIC₁₅`.
    pub hic15: f64,
    /// The peak acceleration, in g.
    pub peak_g: f64,
    /// The pulse's length.
    pub duration: Seconds,
}

impl Severity {
    /// The same blow where what is struck weighs `other`, not immovable, against a segment of `mass`, kg: the two stop each other
    /// as one of the reduced mass `r m` on the same spring, so the pulse is `√r` as long and the segment's peak `√r` as high, and the HIC goes by `r^1.75`.
    #[must_use]
    pub fn between(self, mass: f64, other: f64) -> Self {
        let r = if other.is_finite() { det::sqrt(det::max(other, 0.0) / (det::max(other, 0.0) + mass)) } else { 1.0 };
        Self {
            hic15: self.hic15 * det::pow(r, 3.5),
            peak_g: self.peak_g * r,
            duration: Seconds::new(self.duration.value() * r),
        }
    }
}
