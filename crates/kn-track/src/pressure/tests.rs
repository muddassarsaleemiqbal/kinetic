//! TR-02 (`tracks.md` §8): the peak-to-mean pressure under seven road wheels against the ground run's tension, within
//! the NTVPM envelope; the limits of a belt too tight to bow (Bekker's uniform sinkage) and the load carried.

use kn_terrain_soil::SoilKind;
use kn_units::{Meters, Newtons};

use super::*;
use crate::shoe::sinkage;

/// A 20 t excavator's side: seven road wheels on 0.19 m links under a 0.6 × 3.6 m run carrying 98 kN.
fn rollers() -> (Rollers, Newtons) {
    let r = Rollers { count: 7, pitch: Meters::new(0.19), width: Meters::new(0.6), run: Meters::new(3.6) };
    (r, Newtons::new(20_000.0 * 9.806_65 / 2.0))
}

#[test]
fn tr02_peak_to_mean_falls_with_tension_inside_the_ntvpm_envelope() {
    let (r, w) = rollers();
    for kind in [SoilKind::Loam, SoilKind::Clay, SoilKind::Snow] {
        let law = kind.params().sinkage;
        let mut last = f64::INFINITY;
        for kn in [5.0, 10.0, 15.0, 20.0, 25.0, 60.0, 300.0] {
            let cell = Cell::solve(&r, &law, Newtons::new(kn * 1e3), w).unwrap();
            let ratio = cell.peak().value() / cell.mean().value();
            println!(
                "{kind:?} T {kn} kN: peak/mean {ratio:.2}, wheels sunk {:.1} mm, midway {:.1} mm",
                1e3 * cell.wheel_sinkage().value(),
                1e3 * cell.middle_sinkage().value()
            );
            assert!(ratio <= last * (1.0 + 1e-3), "{kind:?} at {kn} kN: {ratio} after {last}");
            last = ratio;
            // Snow (n = 1.5) stiffens as it sinks half a metre, so its pressure stays near uniform: only printed.
            // Wong & Preston-Thomas's 1.4–2.2 on sandy loam over the static tensions a 20 t excavator is adjusted to (12–25 kN,
            // `tracks.md` §3.2), with TR-02's ±10 %.
            // Firm clay (n = 0.13) sinks nanometres at these pressures: it is rigid ground, where the wheels carry
            // everything on their own shoes (S / p, the slack limit below), outside the soft-soil envelope.
            if kind == SoilKind::Clay {
                assert!((ratio / (3.6 / 7.0 / 0.19) - 1.0).abs() < 1e-3, "clay at {kn} kN: {ratio}");
            } else if kind == SoilKind::Loam && (10.0..=25.0).contains(&kn) {
                assert!((1.4 * 0.9..=2.2 * 1.1).contains(&ratio), "{kind:?} at {kn} kN: {ratio}");
            }
        }
    }
}

#[test]
fn a_belt_with_no_tension_leaves_each_wheel_its_own_shoe() {
    // With the belt carrying nothing between the wheels, each wheel's share stands on one shoe: peak/mean = S / p.
    let (r, w) = rollers();
    let law = SoilKind::Loam.params().sinkage;
    let cell = Cell::solve(&r, &law, Newtons::new(1.0), w).unwrap();
    let ratio = cell.peak().value() / cell.mean().value();
    assert!((ratio / (3.6 / 7.0 / 0.19) - 1.0).abs() < 1e-3, "{ratio}");
}

#[test]
fn a_belt_too_tight_to_bow_sinks_as_bekkers_uniform_track_and_carries_its_load() {
    let (r, w) = rollers();
    let law = SoilKind::Loam.params().sinkage;
    let cell = Cell::solve(&r, &law, Newtons::new(1.0e9), w).unwrap();
    let uniform = sinkage(&law, r.width, r.run, w).value();
    assert!(
        (cell.wheel_sinkage().value() / uniform - 1.0).abs() < 1e-3,
        "{} against {uniform}",
        cell.wheel_sinkage().value()
    );
    assert!((cell.peak().value() / cell.mean().value() - 1.0).abs() < 2e-3);
    // The line load along the run carries the track's weight (trapezoid over 7 × 256 intervals).
    let n = 7 * 2048;
    let h = 3.6 / f64::from(n);
    for t in [20e3, 60e3] {
        let c = Cell::solve(&r, &law, Newtons::new(t), w).unwrap();
        let carried: f64 = (0..n).map(|i| h * c.line_load(Meters::new((f64::from(i) + 0.5) * h))).sum();
        assert!((carried / w.value() - 1.0).abs() < 1e-3, "{t}: {carried}");
    }
}
