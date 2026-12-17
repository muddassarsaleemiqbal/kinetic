//! ATMO-04 (MIL-F-8785C §3.7.2.2; MIL-HDBK-1797 §4.7.3.1): the discrete filters keep the continuous spectra's
//! variances and shapes, and a long record's sample variances match them.

use kn_units::{Meters, MetersPerSecond, Seconds};

use super::super::scales::scales;
use super::{DrydenState, Filters, Section};

const DT: f64 = 1.0 / 240.0;
const V: f64 = 50.0;

fn atmo_04_scales() -> super::Scales {
    scales(Meters::new(100.0), MetersPerSecond::new(15.0), MetersPerSecond::new(1.5))
}

/// The variance a section passes from white noise of one-sided PSD 1: `π / Δt · Σ h_k²` over its impulse response.
fn passed(section: &Section) -> f64 {
    let mut state = [0.0; 2];
    let mut sum = 0.0;
    for k in 0..2_000_000 {
        let h = section.step(&mut state, if k == 0 { 1.0 } else { 0.0 });
        sum += h * h;
    }
    sum * core::f64::consts::PI / DT
}

/// `|H(e^{jωΔt})|²` of a section (`sin_cos` gives the imaginary part first).
fn response(section: &Section, omega: f64) -> f64 {
    let (i1, r1) = kn_math::det::sin_cos(-omega * DT);
    let (i2, r2) = kn_math::det::sin_cos(-2.0 * omega * DT);
    let ([b0, b1, b2], [a1, a2]) = (section.b, section.a);
    let num = (b0 + b1 * r1 + b2 * r2, b1 * i1 + b2 * i2);
    let den = (1.0 + a1 * r1 + a2 * r2, a1 * i1 + a2 * i2);
    (num.0 * num.0 + num.1 * num.1) / (den.0 * den.0 + den.1 * den.1)
}

/// ATMO-04, the filters: at V = 50 m/s, 100 m, W₂₀ = 15 m/s each discrete filter passes its component's variance
/// `σ²` within 1 %, and its power at `ω = 0.1/τ, 1/τ, 10/τ` is the Dryden spectrum's within 0.1 dB:
/// `Φ_u = σ_u² (2 L_u / π V) / (1 + (τω)²)`, `Φ_w = σ_w² (L_w / π V)(1 + 3(τω)²) / (1 + (τω)²)²`.
#[test]
fn atmo_04_the_discrete_filters_keep_the_dryden_spectra() {
    let sc = atmo_04_scales();
    let f = Filters::new(&sc, V, 10.0, DT);
    let pi = core::f64::consts::PI;
    let [lu, lv, lw] = sc.length.map(Meters::value);
    let [su, sv, sw] = sc.sigma.map(MetersPerSecond::value);
    for (section, sigma) in [(&f.u, su), (&f.v, sv), (&f.w, sw)] {
        let got = passed(section);
        assert!(((got - sigma * sigma) / (sigma * sigma)).abs() < 0.01, "{got} against {}", sigma * sigma);
    }
    let decibels = |a: f64, b: f64| 10.0 * kn_math::det::log10(a / b);
    for x in [0.1, 1.0, 10.0] {
        let (tu, tw) = (lu / V, lw / V);
        let (wu, ww) = (x / tu, x / tw);
        let phi_u = su * su * 2.0 * lu / (pi * V) / (1.0 + x * x);
        let phi_w = sw * sw * lw / (pi * V) * (1.0 + 3.0 * x * x) / ((1.0 + x * x) * (1.0 + x * x));
        assert!(decibels(response(&f.u, wu), phi_u).abs() < 0.1, "u at {x}/τ");
        assert!(decibels(response(&f.w, ww), phi_w).abs() < 0.1, "w at {x}/τ");
        let phi_v = sv * sv * lv / (pi * V) * (1.0 + 3.0 * x * x) / ((1.0 + x * x) * (1.0 + x * x));
        assert!(decibels(response(&f.v, x * V / lv), phi_v).abs() < 0.1, "v at {x}/τ");
    }
}

/// ATMO-04, the record: 120 s at 240 Hz for 64 bodies (independent noise), each after 32 s to settle from rest
/// (six of `u`'s correlation times), the sample variances of `u`, `v`, `w` match `σ²` within 8 %. One 120 s record
/// holds only about 23 of `u`'s correlation times, so alone it scatters by about 30 %; the case is read over the
/// bodies together. The same key gives the same bits.
#[test]
fn atmo_04_a_long_record_has_the_dryden_variances() {
    let sc = atmo_04_scales();
    let mut sums = [0.0; 3];
    let (settle, steps, bodies) = (7_680_u64, 28_800_u64, 64_u64);
    for body in 0..bodies {
        let mut state = DrydenState::REST;
        for step in 0..settle + steps {
            let g = state.step((7, body, step), &sc, MetersPerSecond::new(V), Meters::new(10.0), Seconds::new(DT));
            if step >= settle {
                for (s, x) in sums.iter_mut().zip(g.linear) {
                    *s += x * x;
                }
            }
        }
    }
    let n = 28_800.0 * 64.0;
    for (sum, sigma) in sums.iter().zip(sc.sigma) {
        let (got, want) = (sum / n, sigma.value() * sigma.value());
        assert!(((got - want) / want).abs() < 0.08, "{got} against {want}");
    }
    let mut a = DrydenState::REST;
    let mut b = DrydenState::REST;
    let one =
        |s: &mut DrydenState| s.step((7, 3, 11), &sc, MetersPerSecond::new(V), Meters::new(10.0), Seconds::new(DT));
    assert!(one(&mut a) == one(&mut b) && a == b);
}
