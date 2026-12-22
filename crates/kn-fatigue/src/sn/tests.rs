//! S–N curves against EN 1993-1-9's and EN 1999-1-3's own numbers.

use kn_units::Pascals;

use super::{Curve, Detail, Mean};

fn mpa(value: f64) -> Pascals {
    Pascals::new(value * 1e6)
}

fn close(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual / expected - 1.0).abs() <= tolerance
}

/// STR-06: two blocks on an EN 1993-1-9 category 80 detail. Hand values: Δσ_D = 80 (2/5)^⅓ = 58.944 MPa,
/// Δσ_L = Δσ_D (1/20)^⅕ = 32.377 MPa; N(120) = 2 × 10⁶ (80/120)³ = 592,593; N(50) = 5 × 10⁶ (58.944/50)⁵ =
/// 11,385,093. So 5 × 10⁵ cycles at 120 MPa and 2 × 10⁶ at 50 MPa sum to D = 0.84375 + 0.17567 = 1.01942, and the
/// detail breaks 1,778,921 cycles into the second block. Tolerance 0.1 %.
#[test]
fn str_06_two_blocks_on_category_80_break_in_the_second() {
    let curve = Curve::steel(mpa(80.0));
    assert!(close(curve.knee().value(), 58.944_504e6, 1e-6));
    assert!(close(curve.cutoff().value(), 32.377_053e6, 1e-6));
    let first = curve.cycles(mpa(120.0)).unwrap_or(f64::INFINITY);
    let second = curve.cycles(mpa(50.0)).unwrap_or(f64::INFINITY);
    assert!(close(first, 592_592.593, 1e-3));
    assert!(close(second, 11_385_092.667, 1e-3));
    let sum = 5e5 / first + 2e6 / second;
    assert!(close(sum, 1.019_418_311, 1e-3));
    let breaks_after = (1.0 - 5e5 / first) * second;
    assert!(close(breaks_after, 1_778_920.729, 1e-3));
    assert_eq!(curve.cycles(mpa(32.0)), None, "below the cut-off a range does no damage");
    assert!(curve.damage(mpa(32.0)).abs() < f64::MIN_POSITIVE);
}

/// EN 1999-1-3's example as TALAT 2402 gives it: Δσ_C = 18 MPa with m₁ = 3.37 has its cut-off at 7.9 MPa
/// (hand: 18 (2/5)^(1/3.37) (1/20)^(1/5.37) = 7.851 MPa). Shear: Δτ_L = Δτ_C (2/100)^⅕ = 0.4573 Δτ_C.
#[test]
fn aluminium_and_shear_curves_have_their_cut_offs() {
    let aluminium = Curve::aluminium(mpa(18.0), 3.37);
    assert!(close(aluminium.cutoff().value(), 7.850_764e6, 1e-6));
    assert!((aluminium.cutoff().value() / 1e6 - 7.9).abs() < 0.05);
    let shear = Curve::shear(mpa(100.0));
    assert!(close(shear.cutoff().value(), 45.730_505e6, 1e-6));
    assert!(close(shear.cycles(mpa(100.0)).unwrap_or(0.0), 2e6, 1e-12));
}

/// The mean-stress corrections. Goodman with f_u = 470 MPa: 100 MPa about a 235 MPa mean counts as 200; about a
/// compressive mean, as 100. Relieved (EN 1993-1-9 §7.2.1(2)): 100 MPa about −20 MPa is 30 in tension plus
/// 0.6 × 70 in compression = 72; wholly in compression it is 60. Welded counts the range whatever its mean.
#[test]
fn mean_stress_corrections_count_the_hand_ranges() {
    let goodman = Mean::Goodman { ultimate: mpa(470.0) };
    assert!(close(goodman.effective(mpa(100.0), mpa(235.0)).value(), 200e6, 1e-12));
    assert!(close(goodman.effective(mpa(100.0), mpa(-150.0)).value(), 100e6, 1e-12));
    assert!(close(Mean::Relieved.effective(mpa(100.0), mpa(-20.0)).value(), 72e6, 1e-12));
    assert!(close(Mean::Relieved.effective(mpa(100.0), mpa(-100.0)).value(), 60e6, 1e-12));
    let welded = Detail::welded(mpa(80.0));
    assert!(close(welded.damage(mpa(120.0), mpa(-300.0)), 1.0 / 592_592.593, 1e-9));
}

/// A detail twice as lasting takes twice the cycles at any range over its knee.
#[test]
fn a_detail_of_a_good_lot_lasts_its_share_longer() {
    let curve = Curve::steel(Pascals::new(71e6));
    let good = curve.lasting(2.0);
    let range = Pascals::new(120e6);
    let ratio = good.cycles(range).unwrap() / curve.cycles(range).unwrap();
    assert!((ratio - 2.0).abs() < 1e-9, "{ratio}");
}
