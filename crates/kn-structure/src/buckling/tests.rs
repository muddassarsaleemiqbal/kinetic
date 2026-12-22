//! STR-03: a CHS 60.3 × 3.2 S355 column, by hand.

use kn_units::{Meters, Newtons, Pascals};

use super::{Column, Curve, Stepped};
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

/// A 28 mm rod out 1 m of a 100/115 mm barrel 1.7 m long buckles at 22.1 kN, where `tan (k₁ L₁) / k₁ +
/// tan (k₂ L₂) / k₂` is nought: 2.6 times what it would were it all rod. With one
/// section all along it is Euler's column, and of 500 MPa steel it stands EN 1993-1-1's curve c of its squash load.
#[test]
fn a_hydraulic_rod_buckles_as_a_column_of_two_sections() {
    let ram = |barrel: [f64; 2], lengths: [f64; 2]| Stepped {
        barrel: barrel.map(Meters::new),
        rod: Meters::new(0.028),
        lengths: lengths.map(Meters::new),
        modulus: Pascals::new(210e9),
        yield_strength: Pascals::new(500e6),
    };
    let stepped = ram([0.1, 0.115], [1.7, 1.0]);
    let p = stepped.critical().value();
    let second = |a: f64, b: f64| core::f64::consts::PI / 64.0 * (b.powi(4) - a.powi(4));
    let k = |i: f64| (p / (210e9 * i)).sqrt();
    let [k1, k2] = [k(second(0.1, 0.115)), k(second(0.0, 0.028))];
    let left = (k1 * 1.7).tan() / k1 + k2.tan() / k2;
    assert!(left.abs() < 1e-6, "{left} m off, at {p} N");
    let euler = |l: f64| core::f64::consts::PI.powi(2) * 210e9 * second(0.0, 0.028) / (l * l);
    assert!(near(ram([0.0, 0.028], [0.4, 0.8]).critical().value(), euler(1.2), 1e-9));

    // What it carries falls as it folds: a hand's breadth down, its hinge's 1.83 kN·m over its bow.
    let held = stepped.resistance();
    let first = 500e6 * 0.028f64.powi(3) / 6.0 / held.value();
    let bow = (first * first + 0.1 * 2.7 / 2.0).sqrt();
    assert!(near(stepped.after(Meters::new(0.1), held).value(), 500e6 * 0.028f64.powi(3) / 6.0 / bow, 1e-12));
    assert!(near(stepped.after(Meters::new(0.0), held).value(), held.value(), 1e-12));
}
