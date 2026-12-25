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

/// The nose's slopes in a stream from behind, against the pressure integrated numerically: a flat plate's `4 √((1 − ξ)/ξ)` for each radian and, for the
/// bent nose's own, the hinge moment of the whole plate less that of its mirror. A quarter-chord flap: 0.649 52 / E² = 10.392 for the one.
#[test]
fn a_flap_is_the_nose_of_a_wing_blown_from_behind() {
    let flap = Flap::new(0.25);
    let (by_angle, by_set) = flap.backwards();
    let (nose, count) = (core::f64::consts::FRAC_PI_3, 200_000_u32);
    let (mut angle, mut set) = (0.0, 0.0);
    // The nose bent by a radian: thin-airfoil theory's `A₀` and its sum in closed form.
    let strength = |phi: f64| {
        let ends = (0.5 * (phi + nose)).sin().abs() / (0.5 * (phi - nose)).sin().abs();
        4.0 * (nose / PI / (0.5 * phi).tan() - ends.ln() / PI)
    };
    let step = nose / f64::from(count);
    for i in 0..count {
        let phi = (f64::from(i) + 0.5) * step;
        let (at, width) = (0.5 * (1.0 - phi.cos()), 0.5 * phi.sin() * step);
        angle += 4.0 / (0.5 * phi).tan() * (0.25 - at) * width;
        set += strength(phi) * (0.25 - at) * width;
    }
    let share = 0.7 / 0.0625;
    assert!((by_angle + share * angle).abs() < 1e-4 * share, "{by_angle} against {}", -share * angle);
    assert!((by_set - share * set).abs() < 1e-4 * share, "{by_set} against {}", share * set);
    assert!((angle / 0.0625 - 10.392).abs() < 1e-2, "{angle}");
}

/// Over the whole circle a flap's hinge moment has no step in it: forwards and little by little into the stall it is what it was, square on it is half a plate's,
/// and straight from behind it is nothing for a flap that is not set and blows a set one further over. It went on along its forward slope to a jump of 3.5 times
/// the stream's pressure at half a turn.
#[test]
fn a_flaps_moment_goes_round_the_circle_without_a_step() {
    let section = Section::thin(0.008);
    let still = Flap::new(0.25);
    let set = Flap { deflection: Radians::new(10.0 * DEG), ..still };
    for flap in [still, set] {
        let at = |deg: f64| flap.hinge_on(&section, Radians::new(deg * DEG), 0.0);
        assert!((at(8.0) - flap.hinge_coefficient(Radians::new(8.0 * DEG))).abs() < 1e-12);
        let mut before = at(-180.0);
        assert!((before - at(180.0)).abs() < 1e-9);
        for i in 1..=3_600_u32 {
            let now = at(-180.0 + 0.1 * f64::from(i));
            assert!((now - before).abs() < 0.06, "{i}: {before} to {now}");
            before = now;
        }
    }
    assert!((still.hinge_on(&section, Radians::new(90.0 * DEG), 0.0) + 1.0).abs() < 1e-12);
    assert!(still.hinge_on(&section, Radians::new(PI), 0.0).abs() < 1e-12);
    assert!(set.hinge_on(&section, Radians::new(PI), 0.0) > 0.2);
}
