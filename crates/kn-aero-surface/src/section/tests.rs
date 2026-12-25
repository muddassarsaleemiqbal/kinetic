//! The section's few tests, against hand calculations.

use core::f64::consts::{FRAC_PI_2, PI};

use kn_units::Radians;

use crate::Section;

/// One degree, rad.
const DEG: f64 = PI / 180.0;

/// A thin airfoil at 5° has `c_l = 2π α = 0.548311` and its constant profile drag; at Mach 0.6 Prandtl–Glauert
/// raises the slope by `1/√(1 − 0.36) = 1.25` exactly, so `c_l = 0.685389` (to 1e-12).
#[test]
fn a_thin_airfoil_has_its_lift_slope() {
    let s = Section::thin(0.008);
    let c = s.coefficients(Radians::new(5.0 * DEG), 0.0);
    assert!((c.lift - 2.0 * PI * 5.0 * DEG).abs() < 1e-12, "lift {}", c.lift);
    assert!((c.drag - 0.008).abs() < 1e-12, "drag {}", c.drag);
    assert!(c.moment.abs() < 1e-12);
    let fast = s.coefficients(Radians::new(5.0 * DEG), 0.6);
    assert!((fast.lift - 1.25 * 2.0 * PI * 5.0 * DEG).abs() < 1e-12, "lift at M 0.6 {}", fast.lift);
}

/// Drag divergence is where the drag grows by 0.1 for each Mach number: for 12 % of thickness and no lift at Korn's 0.87 − 0.12 = 0.75. Lock's
/// `20 (M − M_crit)⁴` has that slope 0.10772 past where it starts, and has come to 0.0026930 there; at Mach 0.64 there is none yet.
#[test]
fn wave_drag_has_its_slope_at_divergence() {
    let s = Section::thin(0.008);
    let wave = |mach: f64| s.coefficients(Radians::new(0.0), mach).drag - 0.008;
    let slope = (wave(0.751) - wave(0.749)) / 0.002;
    assert!((slope - 0.1).abs() < 1e-5 && (wave(0.75) - 0.002_693_0).abs() < 1e-7, "{slope}, {}", wave(0.75));
    assert!(wave(0.64).abs() < 1e-15, "{}", wave(0.64));
}

/// Broadside, at 90°, the section is a flat plate: Viterna–Corrigan's `c_d = C_D,max = 2.0` (the cap; AR 1,000),
/// no lift, and the centre of pressure at mid-chord, so `c_m = −0.25 · 2.0 = −0.5` (to 1e-9). At 180° the lift is
/// zero again, and the section is the same at −90° with lift and moment mirrored.
#[test]
fn broadside_the_section_is_a_flat_plate() {
    let s = Section::thin(0.008);
    let c = s.coefficients(Radians::new(FRAC_PI_2), 0.0);
    assert!((c.drag - 2.0).abs() < 1e-9, "drag {}", c.drag);
    assert!(c.lift.abs() < 1e-9, "lift {}", c.lift);
    assert!((c.moment + 0.5).abs() < 1e-9, "moment {}", c.moment);
    let back = s.coefficients(Radians::new(PI), 0.0);
    assert!(back.lift.abs() < 1e-9, "lift at 180° {}", back.lift);
    let under = s.coefficients(Radians::new(-FRAC_PI_2), 0.0);
    assert!((under.drag - 2.0).abs() < 1e-9 && (under.moment - 0.5).abs() < 1e-9, "at −90° {under:?}");
}

/// Around the whole circle in steps of 0.01°, lift, drag and moment never jump by more than their slope allows: no
/// step changes any of them by more than 0.002 (the attached slope 2π gives 0.0011 a step), so every join (the
/// stalls, 90°, the reversed stall) is continuous; the highest lift is within 1 % of `c_l,max = 1.5`.
#[test]
fn round_the_circle_nothing_jumps() {
    let s = Section::thin(0.008);
    let mut last = s.coefficients(Radians::new(-PI + 1e-9), 0.0);
    let mut top = f64::MIN;
    for k in 1..=36_000_u32 {
        let alpha = -PI + 1e-9 + f64::from(k) * 0.01 * DEG;
        let c = s.coefficients(Radians::new(alpha), 0.0);
        let jump = (c.lift - last.lift).abs().max((c.drag - last.drag).abs()).max((c.moment - last.moment).abs());
        assert!(jump < 0.002, "a jump of {jump} at {:.2}°", alpha / DEG);
        top = top.max(c.lift);
        last = c;
    }
    assert!((top - 1.5).abs() < 0.015, "highest lift {top}");
}

/// A NACA 0012's 1.6 and 0.0058 at 6 million are 1.6 · (1 − 0.3 · 1.255) = 0.998 and 0.0058 · 18^(1/6) = 0.0094 at a third of a million; one with no number of its own is the same at any.
#[test]
fn it_lifts_less_and_drags_more_slowly_blown() {
    let at_six = Section { lift_max: 1.6, lift_min: -1.6, reynolds: 6.0e6, ..Section::thin(0.005_8) };
    let slow = at_six.at(6.0e6 / 18.0);
    assert!((slow.lift_max - 0.997).abs() < 2e-3 && (slow.drag_min - 0.009_39).abs() < 5e-5, "{slow:?}");
    assert!(at_six.at(6.0e6) == at_six && Section::thin(0.01).at(1e5) == Section::thin(0.01));
}
