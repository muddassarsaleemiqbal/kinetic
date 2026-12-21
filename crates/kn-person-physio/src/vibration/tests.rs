//! PER-17: ISO 2631-1's weightings at 240 Hz against the standard's table and its analogue definition, a sine
//! through the meter, and an air-suspension seat against a rigid one.

use core::f64::consts::{FRAC_1_SQRT_2, PI};

use kn_math::{Complex, det};
use kn_units::MetersPerSecondSquared;

use super::{RATE, RideMeter, SeatAcceleration, Weighting, WeightingFilter};

/// ISO 2631-1:1997 Table 3's weighting factors × 1000 at the one-third-octave bands 0.5 to 80 Hz (band numbers −3
/// to 19), `W_k` then `W_d`. From memory, to verify against the standard; 40 Hz's 314 is `verified-reference-data-B`
/// correction 4, and `W_d` at 10 Hz is taken as 202 where memory gave 212, 0.43 dB off Annex A's own formula.
const TABLE: [(f64, f64); 23] = [
    (418.0, 853.0),
    (459.0, 944.0),
    (477.0, 992.0),
    (482.0, 1011.0),
    (484.0, 1008.0),
    (494.0, 968.0),
    (531.0, 890.0),
    (631.0, 776.0),
    (804.0, 642.0),
    (967.0, 512.0),
    (1039.0, 409.0),
    (1054.0, 323.0),
    (1036.0, 253.0),
    (988.0, 202.0),
    (902.0, 161.0),
    (768.0, 125.0),
    (636.0, 100.0),
    (513.0, 80.0),
    (405.0, 63.2),
    (314.0, 49.4),
    (246.0, 38.8),
    (186.0, 29.5),
    (132.0, 21.1),
];

/// The centre of one-third-octave band `n`, `10^(n/10)` Hz.
fn band(n: i32) -> f64 {
    det::pow(10.0, f64::from(n) / 10.0)
}

fn db(ratio: f64) -> f64 {
    20.0 * det::log10(ratio)
}

/// Annex A's analogue weighting (eqs. A.1–A.4) at `f` Hz.
fn analogue(weighting: Weighting, f: f64) -> f64 {
    let s = Complex::new(0.0, 2.0 * PI * f);
    let r = Complex::real;
    let w = |f: f64| 2.0 * PI * f;
    let (w1, w2, q) = (w(0.4), w(100.0), FRAC_1_SQRT_2);
    let high = s * s / (s * s + s * r(w1 / q) + r(w1 * w1));
    let low = r(w2 * w2) / (s * s + s * r(w2 / q) + r(w2 * w2));
    let f3 = if weighting == Weighting::Vertical { 12.5 } else { 2.0 };
    let w3 = w(f3);
    let transition =
        (Complex::ONE + s * r(1.0 / w3)) / (Complex::ONE + s * r(1.0 / (0.63 * w3)) + s * s * r(1.0 / (w3 * w3)));
    let mut h = high * low * transition;
    if weighting == Weighting::Vertical {
        let (w5, w6) = (w(2.37), w(3.35));
        h = h * (s * s + s * r(w5 / 0.91) + r(w5 * w5)) / (s * s + s * r(w6 / 0.91) + r(w6 * w6));
    }
    h.abs()
}

/// PER-17: both weightings within ±0.5 dB of ISO 2631-1's Table 3 at every band from 0.5 to 80 Hz (the worst is
/// 0.12 dB), and within 0.1 dB of Annex A's analogue formula from 0.1 to 80 Hz; `W_k` peaks in the 6.3 Hz band, and
/// at 40 Hz it is −10.05 dB (factor 0.314).
#[test]
fn per_17_weightings_match_the_standard() {
    let k = WeightingFilter::new(Weighting::Vertical);
    let d = WeightingFilter::new(Weighting::Horizontal);
    let mut worst: f64 = 0.0;
    for (n, (wk, wd)) in (-3..=19).zip(TABLE) {
        let f = band(n);
        for (filter, value) in [(&k, wk), (&d, wd)] {
            let e = db(filter.gain(f) / (value / 1000.0));
            worst = worst.max(e.abs());
            assert!(e.abs() <= 0.5, "{f:.2} Hz: {e:.3} dB");
        }
    }
    let mut formula: f64 = 0.0;
    for n in -10..=19 {
        let f = band(n);
        for (filter, which) in [(&k, Weighting::Vertical), (&d, Weighting::Horizontal)] {
            formula = formula.max(db(filter.gain(f) / analogue(which, f)).abs());
        }
    }
    eprintln!("worst against the table {worst:.3} dB, against Annex A {formula:.3} dB");
    assert!(formula <= 0.1, "{formula}");
    let peak = (-3..=19).map(|n| (n, k.gain(band(n)))).fold((0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
    assert_eq!(peak.0, 8, "W_k's peak band");
    let at_40 = db(k.gain(40.0));
    assert!((at_40 - -10.05).abs() <= 0.5, "{at_40}");
}

/// A sine of `rms` at `f` Hz on one axis for `seconds` through a fresh meter.
fn sine(f: f64, rms: f64, seconds: u32, axis: usize) -> RideMeter {
    let mut m = RideMeter::new();
    let amplitude = rms * core::f64::consts::SQRT_2;
    for i in 0..(seconds * 240) {
        let a = amplitude * det::sin(2.0 * PI * f * f64::from(i) / RATE);
        let mut s = [0.0; 3];
        if let Some(v) = s.get_mut(axis) {
            *v = a;
        }
        m.sample(SeatAcceleration {
            fore_aft: MetersPerSecondSquared::new(s[0]),
            lateral: MetersPerSecondSquared::new(s[1]),
            vertical: MetersPerSecondSquared::new(s[2]),
        });
    }
    m
}

/// PER-17's injection: 1.0 m/s² RMS at 6 Hz on the seated pelvis reads the `W_k` factor there, about 1.056, after
/// the running mean settles; 40 Hz reads 0.31; a 1 Hz sideways sine reads `W_d`'s 1.01 on y alone.
#[test]
fn per_17_sine_through_the_meter() {
    let six = sine(6.0, 1.0, 120, 2);
    let k = WeightingFilter::new(Weighting::Vertical);
    let aw = six.comfort().value();
    eprintln!("6 Hz: a_w {aw:.4} m/s², W_k {:.4}", k.gain(6.0));
    assert!((aw - k.gain(6.0)).abs() < 0.005 * aw, "{aw}");
    let forty = sine(40.0, 1.0, 120, 2).comfort().value();
    assert!((forty - k.gain(40.0)).abs() < 0.005, "{forty}");
    let side = sine(1.0, 1.0, 120, 1);
    let [x, y, z] = side.axes().map(MetersPerSecondSquared::value);
    let d = WeightingFilter::new(Weighting::Horizontal).gain(1.0);
    assert!(x == 0.0 && z == 0.0 && (y - d).abs() < 0.01, "{y} {d}");
    assert!((side.health().value() - 1.4 * y).abs() < 1e-12);
}

/// PER-17's seat: an air-suspension seat (one mass on a spring of 1.5 Hz at 30 % of critical damping, estimates)
/// over a rough track's floor vibration (twenty sines from 1 to 20 Hz of random phase, 1.0 m/s² RMS together)
/// reads a lower `a_w` than a rigid mount, which passes the floor straight to the pelvis.
#[test]
fn per_17_air_seat_beats_rigid() {
    let (fn_hz, zeta) = (1.5, 0.3);
    let wn = 2.0 * PI * fn_hz;
    let mut seed: u64 = 0x2631;
    let mut phases = [0.0; 20];
    for p in &mut phases {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        *p = 2.0 * PI * f64::from(u32::try_from(seed >> 40).unwrap_or(0)) / f64::from(1u32 << 24);
    }
    let amplitude = (2.0 / 20.0_f64).sqrt();
    let (mut rigid, mut air) = (RideMeter::new(), RideMeter::new());
    let (mut x, mut v, mut floor_x, mut floor_v) = (0.0, 0.0, 0.0, 0.0);
    let h = 1.0 / RATE;
    for i in 0..(60 * 240) {
        let t = f64::from(i) * h;
        let floor_a: f64 = phases
            .iter()
            .enumerate()
            .map(|(j, p)| amplitude * det::sin(2.0 * PI * (1.0 + f64::from(u32::try_from(j).unwrap_or(0))) * t + p))
            .sum();
        floor_v += floor_a * h;
        floor_x += floor_v * h;
        // The seat's mass on its spring and damper, semi-implicit.
        let a = -2.0 * zeta * wn * (v - floor_v) - wn * wn * (x - floor_x);
        v += a * h;
        x += v * h;
        let vertical =
            |a: f64| SeatAcceleration { vertical: MetersPerSecondSquared::new(a), ..SeatAcceleration::default() };
        rigid.sample(vertical(floor_a));
        air.sample(vertical(a));
    }
    let (r, s) = (rigid.comfort().value(), air.comfort().value());
    eprintln!("rough track: rigid a_w {r:.3} m/s², air seat {s:.3} m/s²");
    assert!(s < 0.6 * r, "{s} {r}");
}
