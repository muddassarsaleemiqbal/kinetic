//! The radiation damping and its memory against hand values.

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramsPerCubicMeter, MetersPerSecondSquared};

use super::across::across;
use super::{Kernel, Memory, damping, radiation};
use crate::strip::Section;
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

/// Boxes 2 m wide in sway and roll at `ω √(B/2g)` = 1, against a solution of the same form apart from this code whose waves far off carry
/// what the pressure on the hull does within 0.1 %: `b / ρ √g` = 1.622, −0.398 and 0.0975 for one 1 m deep and full (`σ` = 0.98), 0.522, 0.139 and 0.037 for one half
/// as deep. A round one turning in the water about its middle makes none.
#[test]
fn a_section_makes_waves_as_it_sways_and_rolls() {
    let at = |draft: f64, full: f64| {
        let a = across(&Section { beam: 2.0, draft, area: 2.0 * draft * full }, 1.0);
        [a.sway, a.both, a.roll]
    };
    for (got, by) in [(at(1.0, 0.98), [1.6218, -0.3973, 0.0972]), (at(0.5, 0.95), [0.5217, 0.1389, 0.0370])] {
        assert!(got.iter().zip(by).all(|(g, b)| (g - b).abs() < 0.004 * b.abs() + 1e-4), "{got:?} against {by:?}");
    }
    let [sway, both, roll] = at(1.0, core::f64::consts::FRAC_PI_4);
    assert!(sway > 1.0 && both.abs() < 1e-12 && roll.abs() < 1e-12);
}

/// The waves say what a hull carries at once and what only slowly (Ogilvie 1964). A half-round section swaying slowly carries `½ ρ π R²`, and quickly `4/π²` of it, the
/// double body's with its surface a node (Newman 1977, §6.17); its damping's own sum gives that within 2 %. So long a hull is one a station cuts the same everywhere.
#[test]
fn what_a_hull_carries_quickly_is_what_its_waves_leave() {
    let half = Section { beam: 2.0, draft: 1.0, area: 0.5 * core::f64::consts::PI };
    let fit = super::sideways(&[(0.0, 1.0, half)], (SEA, G), 0.0);
    let slow = SEA * 0.5 * core::f64::consts::PI;
    let quick = 1.0 - fit.sway.slow() / slow;
    assert!((quick - 4.0 / (core::f64::consts::PI * core::f64::consts::PI)).abs() < 0.02, "{quick}");
    let shell = HydroMesh::cuboid(DVec3::new(10.0, 2.0, 4.0));
    let (level, water) = (waterline(&shell, CubicMeters::new(40_000.0 / SEA)), KilogramsPerCubicMeter::new(SEA));
    let fit = radiation(&shell, level, 10, (water, MetersPerSecondSquared::new(G)));
    let all = crate::added_mass(&shell, level, 10, water);
    let (quick, late) = all.quick(&fit).unwrap();
    assert!((quick.mass.z_axis.z + late.mass.z_axis.z - all.mass.z_axis.z).abs() < 1e-9 * all.mass.z_axis.z);
    assert!((0.2..0.6).contains(&(quick.mass.z_axis.z / all.mass.z_axis.z)), "{quick:?}");
}

/// The same hull with its body's origin 1.5 m aft and 0.4 m down of its middle makes the same waves, from places that much further ahead and up.
#[test]
fn a_hulls_waves_know_nothing_of_where_it_is_measured_from() {
    let water = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(G));
    let of = |off: DVec3| {
        let half = DVec3::new(5.0, 1.0, 2.0);
        let shell = HydroMesh::block(off - half, off + half);
        radiation(&shell, waterline(&shell, CubicMeters::new(40.0)), 10, water)
    };
    let (middle, off) = (of(DVec3::ZERO), of(DVec3::new(1.5, 0.4, 0.0)));
    assert!((off.heaves - 1.5).abs() < 1e-9 && (off.sways[0] - 1.5).abs() < 1e-9);
    assert!((off.sways[1] - middle.sways[1] - 0.4).abs() < 1e-9);
    for (a, b) in [(off.pitch, middle.pitch), (off.yaw, middle.yaw), (off.roll, middle.roll), (off.sway, middle.sway)] {
        assert!((a.gain / b.gain - 1.0).abs() < 1e-6 && (a.peak / b.peak - 1.0).abs() < 1e-6, "{a:?} {b:?}");
    }
}
