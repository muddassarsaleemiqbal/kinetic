//! PER-06: the HIC formula (±1 %, a check of the formula alone) and the severity table.

use kn_units::{MetersPerSecond, Seconds};

use super::{HALF_SINE, HALF_SINE_SPAN, SurfacePair, hic15};

const G: f64 = 9.806_65;

/// A square pulse of `A` g lasting `T ≤ 15 ms` has `HIC = T A^2.5` exactly.
#[test]
fn square_pulse() {
    let dt = 1e-5;
    let pulse: Vec<f64> = (0..=1000).map(|i| if (100..=900).contains(&i) { 80.0 } else { 0.0 }).collect();
    let hic = hic15(&pulse, Seconds::new(dt));
    let expect = 0.008 * 80.0_f64.powf(2.5);
    assert!((hic / expect - 1.0).abs() < 0.01, "{hic} vs {expect}");
}

/// The half-sine constant: the best window of `A sin(π t/T)` gives `HALF_SINE · T · A^2.5`, spanning
/// `HALF_SINE_SPAN` of the pulse; and the formula reproduces it on a sampled pulse.
#[test]
fn half_sine() {
    let n = 2000;
    let mut best = (0.0, 0.0);
    for i in 0..n {
        for j in (i + 1)..=n {
            let (a, b) = (f64::from(i) / f64::from(n), f64::from(j) / f64::from(n));
            let mean = ((std::f64::consts::PI * a).cos() - (std::f64::consts::PI * b).cos())
                / (std::f64::consts::PI * (b - a));
            let v = (b - a) * mean.powf(2.5);
            if v > best.0 {
                best = (v, b - a);
            }
        }
    }
    assert!((best.0 / HALF_SINE - 1.0).abs() < 1e-5, "{best:?}");
    assert!((best.1 - HALF_SINE_SPAN).abs() < 0.005);
    let (t, a, dt) = (0.010, 150.0, 1e-5);
    let pulse: Vec<f64> = (0..=1000).map(|i| a * (std::f64::consts::PI * f64::from(i) * dt / t).sin()).collect();
    let hic = hic15(&pulse, Seconds::new(dt));
    assert!((hic / (HALF_SINE * t * a.powf(2.5)) - 1.0).abs() < 0.01, "{hic}");
}

/// Each pair's table gives the research's reference HIC at 3.0, 5.4 and 7.7 m/s on concrete, soil, turf and snow
/// (`prevalidate-person.md` §2.5), and the formula over the pair's own analytic pulse agrees within 1 %, however
/// finely it is sampled (step-rate independent: the pulse comes from the impact speed, not the solver).
#[test]
fn per06_severity_table() {
    let table = [
        (SurfacePair::SteelOrConcrete, [957.0, 4162.0, 10105.0]),
        (SurfacePair::CompactedSoil, [231.0, 1006.0, 2442.0]),
        (SurfacePair::Turf, [82.0, 355.0, 861.0]),
        (SurfacePair::MudOrSnow, [24.0, 106.0, 258.0]),
    ];
    for (pair, refs) in table {
        for (v, r) in [3.0, 5.4, 7.7].into_iter().zip(refs) {
            let s = pair.severity(MetersPerSecond::new(v));
            assert!((s.hic15 / r - 1.0).abs() < 0.02, "{pair:?} {v}: {} vs {r}", s.hic15);
            let omega = pair.frequency();
            for dt in [1.0 / 4800.0 / 4.0, 1e-5] {
                let mut pulse = Vec::new();
                let mut t = 0.0;
                while t <= std::f64::consts::PI / omega + dt {
                    pulse.push((v * omega / G * (omega * t).sin()).max(0.0));
                    t += dt;
                }
                let hic = hic15(&pulse, Seconds::new(dt));
                assert!((hic / s.hic15 - 1.0).abs() < 0.01, "{pair:?} {v} {dt}: {hic} vs {}", s.hic15);
            }
        }
    }
}

/// Peak g grows with the pair's stiffness: concrete's 5.4 m/s blow peaks in the hundreds of g, snow's under 50.
#[test]
fn peaks() {
    let concrete = SurfacePair::SteelOrConcrete.severity(MetersPerSecond::new(5.4));
    let snow = SurfacePair::MudOrSnow.severity(MetersPerSecond::new(5.4));
    assert!(concrete.peak_g > 200.0 && snow.peak_g < 50.0, "{concrete:?} {snow:?}");
    assert!(concrete.duration.value() < 0.006);
}
