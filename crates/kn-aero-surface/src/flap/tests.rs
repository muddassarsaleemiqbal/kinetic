//! The flap's tests: §7.1's AERO-10, its hinge moment.

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians};

use crate::{Flap, Section, Tab, Wing};

/// One degree, rad.
const DEG: f64 = PI / 180.0;

/// A quarter-chord flap's thin-airfoil numbers, against the pressure integrated numerically (adaptive Gauss–Kronrod
/// quadrature of `Δc_p (x − x_h)` over the flap, the flap's camber term summed as its logarithm, to 1e-12): hinge at
/// θ_f = 120°, `τ = 1 − (2π/3 − √3/2)/π = 0.608 998`, `b₁ = −0.565 347` and `b₂ = −0.943 608` per radian (thin-airfoil
/// values of `−0.0099` and `−0.0165` per degree), to 1e-6.
#[test]
fn a_quarter_chord_flap_has_glauerts_numbers() {
    let flap = Flap::new(0.25);
    assert!((flap.tau() - 0.608_998).abs() < 1e-6, "τ {}", flap.tau());
    let (b1, b2) = flap.hinge_slopes();
    assert!((b1 + 0.565_347).abs() < 1e-6 && (b2 + 0.943_608).abs() < 1e-6, "b₁ {b1}, b₂ {b2}");
    let set = Flap { deflection: Radians::new(15.0 * DEG), ..flap };
    let lift = set.applied(Section::thin(0.0)).coefficients(Radians::new(0.0), 0.0).lift;
    assert!((lift - 2.0 * PI * 0.608_998 * 15.0 * DEG).abs() < 1e-5, "Δc_l {lift}");
}

/// AERO-10's hinge moment: a 1.2 m chord, 1 m strip with a quarter-chord flap at 15° in 50 m/s of ρ = 1.225 air at
/// zero geometric angle. At zero angle thin-airfoil theory gives `C_h = b₂ δ = −0.943 608 × 0.261 799 = −0.247 035`,
/// `M_h = q S_f c_f C_h = 1 531.25 × 0.3 × 0.3 × −0.247 035 = −34.045 N·m` (trailing edge up). The lone strip's own
/// trailing vortices bring its angle to −4.9°, which `b₁` adds; the wing's hinge moment is within 3 % of
/// `q S_f c_f (b₁ α + b₂ δ)` at that angle (§7.1). Measured: −27.44 N·m against −27.32, +0.5 %.
#[test]
fn aero_10_hinge_moment() {
    let mut wing = Wing::new(
        vec![crate::Strip {
            start: DVec3::new(0.0, -0.5, 0.0),
            end: DVec3::new(0.0, 0.5, 0.0),
            control: 0.5,
            chord: Meters::new(1.2),
            twist: Radians::new(0.0),
            section: Section::thin(0.008),
            flap: Some(Flap::new(0.25)),
            ice: crate::Ice::default(),
        }],
        DVec3::X,
    );
    wing.set_flap(0, Radians::new(15.0 * DEG));
    // A lone strip of 1 m span still feels its own trailing legs, so its angle comes out a little negative; the
    // reference takes that angle through `b₁`.
    wing.solve(&[DVec3::new(50.0, 0.0, 0.0)], KilogramsPerCubicMeter::new(1.225), MetersPerSecond::new(340.0));
    let moment = wing.hinge_moment(0).map_or(0.0, |m| m.value());
    let gamma = wing.circulation().first().copied().unwrap_or(0.0);
    let section_lift = 2.0 * gamma / (50.0 * 1.2);
    let alpha = section_lift / (2.0 * PI) - 0.608_998 * 15.0 * DEG;
    let expected = 1531.25 * 0.3 * 0.3 * (-0.565_347 * alpha - 0.943_608 * 15.0 * DEG);
    assert!((moment / expected - 1.0).abs() < 0.03, "M_h {moment} N·m against {expected}");
    let still = 1531.25 * 0.3 * 0.3 * (-0.943_608 * 15.0 * DEG);
    assert!((still + 34.045).abs() < 0.01, "the zero-angle hand figure {still}");
}

/// A tab of a fifth of a 30 % elevator, against the pressure integrated numerically (the midpoint rule on two million points of `Δc_p (x − x_h)` over the elevator,
/// the tab's camber as its logarithm): `b₃` = −1.278 21, to 1e-6; a tab as deep as its flap is the flap, `b₂` = −0.943 608 at a quarter chord. Set 10° down, it
/// carries the free elevator up to where its moments cancel, `δ = −(b₃ / b₂) 10°`, and takes a tenth of the lift the elevator then loses.
#[test]
fn a_tab_holds_its_elevator() {
    let ten = Radians::new(10.0 * DEG);
    let whole = Flap { tab: Some(Tab { chord_ratio: 0.25, deflection: ten }), ..Flap::new(0.25) };
    assert!((whole.tab_slope() + 0.943_608).abs() < 1e-6, "{}", whole.tab_slope());
    let mut elevator = Flap { tab: Some(Tab { chord_ratio: 0.06, deflection: ten }), ..Flap::new(0.30) };
    assert!((elevator.tab_slope() + 1.278_210).abs() < 1e-6, "{}", elevator.tab_slope());
    let (_, b2) = elevator.hinge_slopes();
    elevator.deflection = Radians::new(-elevator.tab_slope() / b2 * 10.0 * DEG);
    assert!(elevator.hinge_coefficient(Radians::new(0.0)).abs() < 1e-12);
    assert!((-14.0 * DEG..-11.0 * DEG).contains(&elevator.deflection.value()), "{:?}", elevator.deflection);
    let lift = |f: &Flap| f.applied(Section::thin(0.0)).coefficients(Radians::new(0.0), 0.0).lift;
    let (trimmed, bare) = (lift(&elevator), lift(&Flap { tab: None, ..elevator }));
    assert!(trimmed < 0.0 && trimmed > bare && trimmed < 0.5 * bare, "{trimmed} against {bare}");
}
