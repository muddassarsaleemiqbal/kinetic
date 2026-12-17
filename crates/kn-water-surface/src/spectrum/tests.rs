//! HYDW-02's spectra (Pierson and Moskowitz 1964; Hasselmann et al. 1973; DNV-RP-C205 §3.5), by quadrature against
//! their closed forms.

use kn_units::{Meters, MetersPerSecond, Radians, RadiansPerSecond};

use super::{SeaState, pierson_moskowitz, pierson_moskowitz_peak, spreading};
use crate::dispersion::GRAVITY;

/// `∫ f` from `a` to `b` by Simpson's rule on `n` (even) panels.
fn simpson(f: impl Fn(f64) -> f64, a: f64, b: f64, n: u32) -> f64 {
    let h = (b - a) / f64::from(n);
    let inner: f64 = (1..n).map(|i| f(a + h * f64::from(i)) * if i % 2 == 1 { 4.0 } else { 2.0 }).sum();
    (f(a) + f(b) + inner) * h / 3.0
}

/// HYDW-02's sea: `U₁₀` = 15 m/s over 100 km, `γ` = 3.3.
pub(crate) fn hydw_02_sea() -> SeaState {
    SeaState {
        wind: MetersPerSecond::new(15.0),
        fetch: Meters::new(100_000.0),
        peakedness: 3.3,
        spreading: 10.0,
        heading: Radians::new(0.0),
    }
}

/// The Pierson–Moskowitz spectrum for a 15 m/s wind holds `m₀ = α g² / (5 ω_p⁴)` = 1.441 59 m² (`H_s` = 4.803 m)
/// within 1e-6, by quadrature to 40 rad/s plus the `α g² / 4ω⁴` tail.
#[test]
fn hydw_02_pierson_moskowitz_variance_is_its_closed_form() {
    let peak = pierson_moskowitz_peak(MetersPerSecond::new(15.0));
    let wp = peak.value();
    let closed = 0.0081 * GRAVITY * GRAVITY / (5.0 * wp * wp * wp * wp);
    let top = 40.0;
    let body = simpson(|w| pierson_moskowitz(RadiansPerSecond::new(w), peak), 0.05, top, 400_000);
    let tail = 0.0081 * GRAVITY * GRAVITY / (4.0 * top * top * top * top);
    assert!(((body + tail - closed) / closed).abs() < 1e-6, "{} against {closed}", body + tail);
    assert!((closed - 1.441_59).abs() < 1e-5, "{closed}");
}

/// The JONSWAP sea of HYDW-02: `α = 0.076 (g F / U²)^(−0.22)` = 0.012 027 1, `ω_p` = 0.880 520 rad/s, its density
/// peaks at `ω_p` (γ times the Pierson-shaped value there), and `m₀` by quadrature is 0.586 85 m² (`H_s` = 3.064 m).
#[test]
fn hydw_02_jonswap_shape_and_variance() {
    let sea = hydw_02_sea();
    assert!((sea.alpha() - 0.012_027_1).abs() < 1e-7, "{}", sea.alpha());
    let wp = sea.peak().value();
    assert!((wp - 0.880_520).abs() < 1e-6, "{wp}");
    let at = |w: f64| sea.density(RadiansPerSecond::new(w));
    assert!(at(wp) > at(0.98 * wp) && at(wp) > at(1.02 * wp));
    let plain = SeaState { peakedness: 1.0, ..sea };
    assert!((at(wp) / plain.density(RadiansPerSecond::new(wp)) - 3.3).abs() < 1e-12);
    let m0 = simpson(at, 0.05, 40.0, 400_000);
    assert!((m0 - 0.586_85).abs() < 1e-4, "{m0}");
}

/// The cos-2s spreading integrates to one over a turn for s = 1, 10 and 40, within 1e-9, and peaks on the heading.
#[test]
fn spreading_integrates_to_one() {
    let pi = core::f64::consts::PI;
    for s in [1.0, 10.0, 40.0] {
        let total = simpson(|a| spreading(a, s), -pi, pi, 20_000);
        assert!((total - 1.0).abs() < 1e-9, "s = {s}: {total}");
        assert!(spreading(0.0, s) > spreading(0.3, s));
    }
}
