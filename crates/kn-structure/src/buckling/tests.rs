//! STR-03: a CHS 60.3 × 3.2 S355 column, by hand.

use kn_units::{Meters, Newtons, Pascals};

use super::{Column, Curve};
use crate::Profile;

/// The column at effective length `length`, m.
fn column(length: f64) -> Column {
    let section = Profile::Tube { diameter: Meters::new(0.0603), wall: Meters::new(0.0032) }.properties();
    Column { section, modulus: Pascals::new(210e9), yield_strength: Pascals::new(355e6), length: Meters::new(length) }
}

/// `a` within `tolerance` (a fraction) of `b`.
fn near(a: f64, b: f64, tolerance: f64) -> bool {
    (a / b - 1.0).abs() <= tolerance
}

/// STR-03 (a): 3 m long, λ = 148.4 past the transition 108.1, so Euler's `π² E I / L²` = 54.05 kN; within 0.2 %.
#[test]
fn str_03a_a_long_column_buckles_at_eulers_load() {
    let c = column(3.0);
    assert!(near(c.slenderness(), 148.4, 2e-3) && near(c.transition(), 108.1, 2e-3), "{}", c.slenderness());
    assert!(near(c.critical().value(), 54.05e3, 2e-3), "{}", c.critical().value());
}

/// STR-03 (b): 1 m long, λ = 49.5: Johnson's parabola gives 182.44 kN; EN 1993-1-1 on curve a gives λ̄ = 0.647,
/// χ = 0.8712 and N_b = 177.52 kN; all within 0.2 %. Bowed past its buckle it carries less, and less the more it
/// bows.
#[test]
fn str_03b_a_short_column_by_johnson_and_the_eurocode() {
    let c = column(1.0);
    assert!(near(c.slenderness(), 49.5, 2e-3), "λ {}", c.slenderness());
    assert!(near(c.critical().value(), 182.44e3, 2e-3), "Johnson {}", c.critical().value());
    assert!(near(c.reduction(Curve::A), 0.8712, 2e-3), "χ {}", c.reduction(Curve::A));
    assert!(near(c.resistance(Curve::A).value(), 177.52e3, 2e-3), "N_b {}", c.resistance(Curve::A).value());
    let buckled = c.resistance(Curve::A);
    let (small, large) = (c.after_buckling(Meters::new(0.05), buckled), c.after_buckling(Meters::new(0.1), buckled));
    assert!(small < buckled && large < small && large > Newtons::new(0.0), "{small:?} then {large:?}");
}
