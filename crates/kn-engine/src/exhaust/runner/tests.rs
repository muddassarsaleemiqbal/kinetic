//! A manifold and a pipe against sums by hand.

use super::Runner;

/// A two-litre engine's manifold with 0.12 kg/s of gas at 1,200 K in still air at 300 K. By hand at 1,040 K of metal: μ is
/// 4.88e-5 Pa·s, Re 4 × 0.12 / (π × 0.0545 × 4.88e-5) = 57,400, Nu 259, h 371 W/(m²·K), which with the gas cooling
/// on its way gives 3.2 kW, while the outside loses 5.0 kW; at 960 K, 4.8 kW comes in and 3.8 goes. Between them, red.
#[test]
fn a_petrol_manifold_at_full_load_glows_and_its_books_balance() {
    let mut m = Runner::manifold(2.0, 628.0, 300.0);
    assert!((m.bore - 0.0545).abs() < 5e-4, "{m:?}");
    let mut out = 0.0;
    for _ in 0..3_000 {
        out = m.step(0.12, 1_200.0, (300.0, 0.0), 0.5);
    }
    assert!((960.0..1_040.0).contains(&m.metal) && m.glows(), "{m:?}");
    let [given, lost] = [
        0.12 * 1_120.0 * (1_200.0 - out),
        0.09 * (5.7 * (m.metal - 300.0) + 0.8 * 5.670_374e-8 * (m.metal.powi(4) - 300.0_f64.powi(4))),
    ];
    assert!((given / lost - 1.0).abs() < 1e-6, "{given} W in, {lost} W out");
    // Idling, a tenth of the gas at 700 K, it is far from it.
    for _ in 0..3_000 {
        m.step(0.012, 700.0, (300.0, 0.0), 0.5);
    }
    assert!((430.0..620.0).contains(&m.metal) && !m.glows(), "{m:?}");
}

/// A cold steel pipe, 80 mm by 1.2 m by 1.5 mm, 3.5 kg, takes most of what 0.05 kg/s at 600 K brings at first and little after
/// two minutes; a step of a second and steps of 1/240 s warm it alike.
#[test]
fn a_cold_pipe_holds_the_heat_back_for_a_minute() {
    let start = Runner::pipe(0.08, 1.2, 0.0015, 263.0);
    assert!((start.mass - 3.5).abs() < 0.05, "{start:?}");
    let run = |dt: f64, seconds: u32| {
        let (mut p, mut t) = (start, 0.0);
        let steps = seconds * if dt < 1.0 { 240 } else { 1 };
        for _ in 0..steps {
            t = p.step(0.05, 600.0, (263.0, 0.0), dt);
        }
        (p.metal, t)
    };
    let ([first, late], [fine, whole]) = ([1, 240].map(|s| run(1.0, s)), [1.0 / 240.0, 1.0].map(|dt| run(dt, 60)));
    assert!(first.1 < 510.0 && late.1 > 565.0, "{first:?} {late:?}");
    assert!((fine.0 - whole.0).abs() < 3.0, "{fine:?} {whole:?}");
}
