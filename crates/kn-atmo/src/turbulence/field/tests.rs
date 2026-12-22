//! ATMO-07: the frozen field's spatial coherence against von Kármán's correlation functions, and the gust a 60 m
//! boom feels against the same functions' span average.
//!
//! The references are von Kármán's longitudinal and transverse correlations for integral scale `L` = 100 m,
//! `f(r) = 2^(2/3)/Γ(1/3) ξ^(1/3) K_(1/3)(ξ)` and `g(r) = f(r) − (ξ/2) 2^(2/3)/Γ(1/3) ξ^(1/3) K_(2/3)(ξ)`,
//! `ξ = r / L_vk` (Hinze 1975 §1.7; MIL-HDBK-1797 §4.7.3.2), evaluated to four places with SciPy's Bessel `K`.

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond};

use super::Drifting;
use super::{FrozenField, turbulence, von_karman, von_karman_length};
use crate::turbulence::scales;

/// `f` at 10, 30 and 60 m for `L` = 100 m.
const ALONG: [f64; 3] = [0.8325, 0.6632, 0.4958];
/// `g` at 10, 30 and 60 m for `L` = 100 m.
const ACROSS: [f64; 3] = [0.7779, 0.5602, 0.3583];
/// `(2/b²) ∫₀ᵇ (b − r) g(r) dr` for a 60 m boom across the wind, `L` = 100 m.
const BOOM: f64 = 0.6839;

/// The spectrum holds variance 1 per component (`∫ E dk = 3/2` within 1e-4, by Simpson in `ln k`) and
/// `L_vk = 1.339 L` (to four places).
#[test]
fn von_karman_spectrum_has_unit_variance() {
    let l = 100.0;
    assert!((von_karman_length(l) / l - 1.339).abs() < 5e-4);
    let (a, b, n) = (libm::log(1e-6), libm::log(1e9), 400_000_u32);
    let h = (b - a) / f64::from(n);
    let at = |i: u32| {
        let k = kn_math::det::exp(a + h * f64::from(i));
        von_karman(k, l) * k
    };
    let inner: f64 = (1..n).map(|i| at(i) * if i % 2 == 1 { 4.0 } else { 2.0 }).sum();
    let total = (at(0) + at(n) + inner) * h / 3.0;
    assert!((total - 1.5).abs() < 1e-4, "{total}");
}

/// ATMO-07: over 32 fields and 8 192 points each, the field's coherence of the along-wind component at 10, 30 and
/// 60 m along and across the wind is von Kármán's `f` and `g` within the plan's ±10 %, and the variance of the gust
/// averaged over a 60 m boom across the wind (31 stations) is the span average of `g` within ±10 %. (EN 1991-1-4
/// Annex B's background factor for the same boom and scale is 0.60, more conservative: it is a design code's bound,
/// not von Kármán's turbulence, so the field is checked against the turbulence.)
#[test]
fn atmo_07_frozen_field_has_von_karman_coherence() {
    let points: Vec<DVec3> = (0..8192_u32)
        .map(|i| {
            DVec3::new(
                f64::from(i % 32) * 40.0 + 3.1,
                f64::from(i / 512) * 40.0 + 1.7,
                f64::from((i / 32) % 16) * 80.0 + 7.3,
            )
        })
        .collect();
    let mut var = 0.0;
    let mut along = [0.0; 3];
    let mut across = [0.0; 3];
    let mut boom = 0.0;
    for seed in 0..32 {
        let field = FrozenField::new(seed, Meters::new(100.0));
        let u = |p: DVec3| field.sample(p).x;
        for &DVec3 { x, y, z } in &points {
            let u0 = u(DVec3::new(x, y, z));
            var += u0 * u0;
            for (i, r) in [10.0, 30.0, 60.0].into_iter().enumerate() {
                if let (Some(a), Some(c)) = (along.get_mut(i), across.get_mut(i)) {
                    *a += u0 * u(DVec3::new(x + r, y, z));
                    *c += u0 * u(DVec3::new(x, y, z + r));
                }
            }
            let mean = (0..31_u32).map(|s| u(DVec3::new(x, y, z - 30.0 + 2.0 * f64::from(s)))).sum::<f64>() / 31.0;
            boom += mean * mean;
        }
    }
    for (got, want) in along.iter().zip(ALONG).chain(across.iter().zip(ACROSS)) {
        assert!((got / var / want - 1.0).abs() < 0.10, "{} against {want}", got / var);
    }
    assert!((boom / var / BOOM - 1.0).abs() < 0.10, "{} against {BOOM}", boom / var);
}

/// The field repeats every 1 280 m across and 320 m up (both boxes' common periods), the same seed gives the same
/// field, another seed another, and [`turbulence`] is the field carried downwind, scaled by MIL-F-8785C's
/// intensities (`σ_u` on both horizontal axes, `σ_w` on the vertical).
#[test]
fn frozen_field_is_periodic_seeded_and_advected() {
    let field = FrozenField::new(5, Meters::new(80.0));
    let p = DVec3::new(123.4, 56.7, -890.1);
    let (a, b) = (field.sample(p), field.sample(p + DVec3::new(1280.0, 320.0, -2560.0)));
    assert!((a - b).length() < 1e-9, "{a:?} {b:?}");
    assert!(FrozenField::new(5, Meters::new(80.0)) == field && FrozenField::new(6, Meters::new(80.0)) != field);
    let s = scales(Meters::new(20.0), MetersPerSecond::new(10.0), MetersPerSecond::new(3.0));
    let got = turbulence(&Drifting { field: &field, by: DVec3::new(20.0, 1.25, -7.5) }, p, &s);
    let base = field.sample(p - DVec3::new(20.0, 1.25, -7.5));
    let [su, _, sw] = s.sigma.map(MetersPerSecond::value);
    let want = DVec3::new(base.x * su, base.y * sw, base.z * su);
    assert!((got - want).length() < 1e-12, "{got:?} {want:?}");
}
