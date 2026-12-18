//! The radiation damping and its memory against hand values.

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramsPerCubicMeter, MetersPerSecondSquared};

use super::{Kernel, Memory, damping, radiation};
use crate::{HydroMesh, waterline};

/// Standard gravity, m/s².
const G: f64 = 9.80665;
/// Sea water, kg/m³.
const SEA: f64 = 1025.0;

/// A 2 m wide, 1 m deep section at 2 rad/s: `k B/2` = 0.4079, `Ā` = 2 sin(0.4079) e^{−0.4079} = 0.5268 and
/// `ρ g² Ā²/ω³` = 3 430.113 N·s/m² by hand; slow, it tends to `ρ ω B²`, and still it has none.
#[test]
fn a_section_radiates_by_its_waves_energy_flux() {
    let b = damping(2.0, 1.0, 2.0, SEA, G);
    assert!((b / 3_430.113_038_614_729 - 1.0).abs() < 1e-9, "{b}");
    let slow = damping(2.0, 1.0, 0.01, SEA, G) / (SEA * 0.01 * 4.0);
    assert!((slow - 0.999_979_6).abs() < 1e-6, "{slow}");
    assert!(damping(2.0, 1.0, 0.0, SEA, G).abs() < f64::EPSILON);
}

/// HYDW-03's 10 t box, 5 m by 2 m, floating at 0.9756 m: its heave damping curve has the area `(π/2)` × 28 631.79 and
/// peaks at 1.524 49 rad/s at 19 315.55 N·s/m (adaptive quadrature and a bounded search by hand), so the filter starts
/// at 28 631.79 with `ζ` = 0.486 17; pitch is the same curve times its stations' `Σ x² Δx / L` = 10.3125/5.
#[test]
fn the_box_fits_its_damping_curve_by_area_and_peak() {
    let shell = HydroMesh::cuboid(DVec3::new(5.0, 2.0, 2.0));
    let level = waterline(&shell, CubicMeters::new(10_000.0 / SEA));
    let fit = radiation(&shell, level, 10, (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G)));
    let Kernel { gain, peak, ratio } = fit.heave;
    assert!((gain / 28_631.794_240 - 1.0).abs() < 1e-6, "{gain}");
    assert!((peak / 1.524_488_016 - 1.0).abs() < 1e-5, "{peak}");
    assert!((ratio / 0.486_169_234 - 1.0).abs() < 1e-5, "{ratio}");
    let (top, _) = fit.heave.response(peak);
    assert!((top / 19_315.550_103 - 1.0).abs() < 1e-5, "{top}");
    assert!((fit.pitch.gain / (gain * 10.3125 / 5.0) - 1.0).abs() < 1e-9, "{}", fit.pitch.gain);
    let (stiff, _) = fit.heave.response(0.0);
    assert!(stiff.abs() < f64::EPSILON, "no damping at rest");
}

/// A filter with `K₀` = 2, `ω_p` = 3 and `ζ` = 0.2 under a unit step of speed answers
/// `K₀ e^{−ζ ω_p t} sin(ω_d t)/ω_d`, −0.264 008 at 1.5 s by hand, within 0.05 % of `K₀/ω_d` at 240 Hz, and comes back
/// to nothing: no damping for a steady motion.
#[test]
fn the_memory_answers_a_step_of_speed_as_its_kernel() {
    let kernel = Kernel { gain: 2.0, peak: 3.0, ratio: 0.2 };
    let wd = 3.0 * (1.0_f64 - 0.04).sqrt();
    let mut memory = Memory::default();
    let (mut out, mut worst) = (0.0, 0.0_f64);
    for i in 1..=360 {
        out = memory.push(kernel, 1.0, 1.0 / 240.0);
        let t = f64::from(i) / 240.0;
        let by_hand = 2.0 * kn_math::det::exp(-0.6 * t) * kn_math::det::sin(wd * t) / wd;
        worst = worst.max((out - by_hand).abs());
    }
    assert!((out + 0.264_008_263).abs() < 5e-4 * 2.0 / wd, "{out}");
    assert!(worst < 5e-4 * 2.0 / wd, "{worst}");
    for _ in 0..4800 {
        out = memory.push(kernel, 1.0, 1.0 / 240.0);
    }
    assert!(out.abs() < 1e-6, "{out}");
}
