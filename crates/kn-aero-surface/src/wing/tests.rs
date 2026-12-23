//! The lifting line's tests: §7.1's AERO-01 and AERO-13.

use core::f64::consts::PI;

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond};

use crate::{Section, Wing};

/// AERO-01's wing: rectangular, AR 7.5, S = 16.2 m², a thin section with `C_D0 = 0.008`, in 12 strips.
fn aero_01() -> Wing {
    let span = det::sqrt(16.2 * 7.5);
    Wing::rectangular(Meters::new(span), Meters::new(16.2 / span), 12, Section::thin(0.008))
}

/// Prandtl's lifting-line equation for a rectangular wing of AR 7.5 and `a₀ = 2π`, solved by Glauert's sine series
/// (Glauert, *The Elements of Aerofoil and Airscrew Theory*, 1926, ch. XI; Anderson, *Fundamentals of
/// Aerodynamics*, §5.3.2), here with 80 odd terms collocated at `θ_k = kπ/161`: `C_L/α = 4.772469` per radian and
/// span efficiency `e = 0.940851` (converged to 7 digits from 20 terms on).
fn glauert(n: usize, aspect: f64) -> (f64, f64) {
    let mu = 2.0 * PI / (4.0 * aspect);
    let m = n;
    let mut a = vec![0.0; m * m];
    let mut b = vec![mu; m];
    let size = f64::from(u32::try_from(2 * m + 1).unwrap_or(1));
    for (k, row) in a.chunks_mut(m).enumerate() {
        let theta = f64::from(u32::try_from(k + 1).unwrap_or(0)) * PI / size;
        for (j, cell) in row.iter_mut().enumerate() {
            let order = f64::from(u32::try_from(2 * j + 1).unwrap_or(0));
            *cell = det::sin(order * theta) * (mu * order / det::sin(theta) + 1.0);
        }
    }
    assert!(super::dense::solve(&mut a, &mut b, m));
    let a1 = b.first().copied().unwrap_or(0.0);
    let delta: f64 = b
        .iter()
        .enumerate()
        .skip(1)
        .map(|(j, an)| f64::from(u32::try_from(2 * j + 1).unwrap_or(0)) * (an / a1) * (an / a1))
        .sum();
    (PI * aspect * a1, 1.0 / (1.0 + delta))
}

/// AERO-01: at α = 5° and 55 m/s in ρ = 1.225 kg/m³, the 12-strip wing's lift coefficient is within 2 % of
/// Prandtl's lifting line solved exactly (Glauert's series: `C_L = 0.416476`, against §7.1's 0.414) and its induced
/// drag within 2 % of `C_L²/(π e AR)` with Glauert's `e = 0.9409` (§7.1: about 0.94); lift ≈ 12.4 kN. Measured:
/// +0.6 % (the series is linearised in α, the strips read their angle by `atan2` and their speed with the induced
/// flow) and −0.3 %; lift 12.58 kN. The profile drag, `C_D0 = 0.008`, is the rest of the drag.
#[test]
fn aero_01_finite_wing_lift_and_induced_drag() {
    let (slope, e) = glauert(80, 7.5);
    assert!((slope - 4.772_469).abs() < 1e-5 && (e - 0.940_851).abs() < 1e-5, "series: {slope} {e}");
    let alpha = 5.0 * PI / 180.0;
    let (speed, rho, area, aspect) = (55.0, 1.225, 16.2, 7.5);
    let mut wing = aero_01();
    let air = vec![DVec3::new(det::cos(alpha), 0.0, det::sin(alpha)) * speed; 12];
    let loads = wing.solve(&air, KilogramsPerCubicMeter::new(rho), MetersPerSecond::new(340.0));
    let q_s = 0.5 * rho * speed * speed * area;
    let lift = loads.force.dot(DVec3::new(-det::sin(alpha), 0.0, det::cos(alpha)));
    let drag = loads.force.dot(DVec3::new(det::cos(alpha), 0.0, det::sin(alpha)));
    let (cl, cd) = (lift / q_s, drag / q_s);
    let exact = slope * alpha;
    assert!((cl / exact - 1.0).abs() < 0.02, "C_L {cl} against {exact}");
    assert!((cl / 0.414 - 1.0).abs() < 0.02, "C_L {cl} against §7.1's 0.414");
    assert!((lift - 12_400.0).abs() < 0.02 * 12_400.0, "lift {lift} N");
    let induced = cd - 0.008;
    let expected = cl * cl / (PI * e * aspect);
    assert!((induced / expected - 1.0).abs() < 0.02, "C_Di {induced} against {expected}");
}

/// AERO-13: a 2° gust (5° to 7°) is taken whole in the one solve after it: every strip's circulation is within
/// 0.2 % of 7/5 of its value before, which is the direct solution in the attached range, where lift is linear in α
/// (measured: −0.08 % to −0.1 %, the induced flow's own small nonlinearity).
/// (§2.1: two Gauss–Seidel sweeps left 4–16 % of such a change unsolved.)
#[test]
fn aero_13_a_gust_is_solved_in_one_step() {
    let mut wing = aero_01();
    let at = |deg: f64| vec![DVec3::new(det::cos(deg * PI / 180.0), 0.0, det::sin(deg * PI / 180.0)) * 55.0; 12];
    let (rho, sound) = (KilogramsPerCubicMeter::new(1.225), MetersPerSecond::new(1.0e9));
    wing.solve(&at(5.0), rho, sound);
    let before = wing.circulation().to_vec();
    wing.solve(&at(7.0), rho, sound);
    for (k, (after, before)) in wing.circulation().iter().zip(&before).enumerate() {
        let ratio = after / before;
        assert!((ratio / 1.4 - 1.0).abs() < 0.002, "strip {k}: {ratio} against 1.4");
    }
}

/// Ground effect (§2.1): at a tenth of its span above the ground, Wieselsberger's fit takes
/// `σ = (1 − 0.132)/(1.05 + 0.74) = 0.484 92` of the induced velocity away (NACA TM 77). On AERO-01's rectangular
/// wing that is Prandtl's equation at the aspect ratio `AR/(1 − σ)`, whose loading is fuller and less elliptic: the
/// induced drag factor `C_Di / C_L²` falls to `(1 − σ) e(AR) / e(AR/(1 − σ))` of its free-air value (Glauert's
/// series at both ratios: 0.5151 × 0.9409 / 0.8901 = 0.5445), and the solved wing keeps that within 1 % at 5°
/// (measured 0.5444), lifting more. Against `1 − σ` alone it is 5.7 % over: Wieselsberger's share is the elliptic
/// wing's.
#[test]
fn ground_effect_cuts_the_induced_drag_by_wieselsbergers_share() {
    let span = det::sqrt(16.2 * 7.5);
    let sigma = super::wieselsberger(Meters::new(0.1 * span), Meters::new(span));
    assert!((sigma - 0.868 / 1.79).abs() < 1e-12, "σ {sigma}");
    let alpha = 5.0 * PI / 180.0;
    let air = vec![DVec3::new(det::cos(alpha), 0.0, det::sin(alpha)) * 55.0; 12];
    let (rho, sound) = (KilogramsPerCubicMeter::new(1.225), MetersPerSecond::new(340.0));
    let factor = |wing: &mut Wing| {
        let loads = wing.solve(&air, rho, sound);
        let lift = loads.force.dot(DVec3::new(-det::sin(alpha), 0.0, det::cos(alpha)));
        let drag = loads.force.dot(DVec3::new(det::cos(alpha), 0.0, det::sin(alpha)));
        let q_s = 0.5 * 1.225 * 55.0 * 55.0 * 16.2;
        let (cl, cd) = (lift / q_s, drag / q_s);
        ((cd - 0.008) / (cl * cl), lift)
    };
    let (free, free_lift) = factor(&mut aero_01());
    let mut low = aero_01();
    low.set_ground(Some(Meters::new(0.1 * span)));
    let (ground, ground_lift) = factor(&mut low);
    let ((_, e_free), (_, e_ground)) = (glauert(80, 7.5), glauert(80, 7.5 / (1.0 - sigma)));
    let expected = (1.0 - sigma) * e_free / e_ground;
    assert!((ground / free / expected - 1.0).abs() < 0.01, "{ground} / {free} against {expected}");
    assert!(ground_lift > free_lift, "lift {ground_lift} against {free_lift}");
}

/// A short blade, whose narrow tip strips feel their own wake more than the stream, turned right round in the stream from any other
/// angle and leant along its span: it is never pushed much harder than a flat plate square to the stream, `C_N` = 1.11 + 0.018 Λ
/// (Viterna & Corrigan 1981), where it once lifted itself without end.
#[test]
fn a_short_wing_in_any_stream_is_pushed_no_harder_than_a_plate() {
    let (span, chord) = (2.6, 1.9);
    let section =
        Section { lift_max: 1.3, lift_min: -1.3, thickness: 0.18, aspect: span / chord, ..Section::thin(0.008) };
    let mut wing = Wing::rectangular(Meters::new(span), Meters::new(chord), 8, section);
    let water = KilogramsPerCubicMeter::new(1025.0);
    let (speed, mut worst) = (3.0, 0.0_f64);
    for (step, lean) in (0..432_u32).zip([0.0, 0.5, 1.2].into_iter().cycle()) {
        let angle = f64::from(step) * 7.0 * PI / 180.0;
        let (across, along) = (speed * det::cos(lean), speed * det::sin(lean));
        let stream = DVec3::new(across * det::cos(angle), along, across * det::sin(angle));
        let force = wing.solve(&[stream; 8], water, MetersPerSecond::new(1500.0)).force.length();
        worst = worst.max(force / (0.5 * water.value() * speed * speed * span * chord));
    }
    println!("hardest {worst}");
    assert!(worst > 1.1 && worst < 1.35, "{worst}");
}

/// A wing met from behind loses by its ends as one met from ahead does: its section has 0.7 of the slope backwards, and with Glauert's 4.772 of the
/// `2π` forwards the wing has 3.60 backwards, 0.754 of it. A wake trailing the wrong way gave more than an endless wing's 4.40.
#[test]
fn a_stream_from_behind_turns_the_wake_round() {
    let mut wing = aero_01();
    let (sin, cos) = kn_math::det::sin_cos(4.0_f64.to_radians());
    let n = wing.control_points().count();
    let mut lift = |speed: f64| {
        let air = vec![DVec3::new(cos, 0.0, sin) * speed; n];
        wing.solve(&air, KilogramsPerCubicMeter::new(1.225), MetersPerSecond::new(340.0)).force.z
    };
    let [ahead, behind] = [lift(30.0), lift(-30.0)];
    println!("{ahead} {behind}");
    assert!(ahead * behind < 0.0 && (-behind / ahead - 0.754).abs() < 0.01, "{ahead} {behind}");
}
