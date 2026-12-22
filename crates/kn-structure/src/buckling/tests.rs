//! STR-03: a CHS 60.3 × 3.2 S355 column, by hand.

use kn_units::{Meters, Newtons, Pascals, Radians};

use super::{Column, Curve, Stepped};
use super::{Column, Curve, Held, Unbraced, effective_width};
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
/// An IPE 200 in S355 (makers' tables: `I_z` 142.4 cm⁴, `I_t` 6.98 cm⁴, `I_w` 12,990 cm⁶, `W_pl,y` 220.6 cm³) by hand
/// under an even moment, nothing holding it sideways: over 6 m `M_cr` = 22.91 kN·m and it tips at `χ_LT` 0.257 of its
/// plastic 78.3 kN·m, over 3 m at 0.522 of it under 53.25, over 1 m it all but keeps it. A box as deep, as wide and as
/// long loses little.
#[test]
fn a_beam_nothing_holds_sideways_tips_long_before_it_yields() {
    let m = Meters::new;
    let ipe = Profile::I { depth: m(0.2), width: m(0.1), web: m(0.0056), flange: m(0.0085), root: m(0.012) };
    let beam = |profile: Profile, length: f64| Unbraced {
        section: profile.properties(),
        modulus: Pascals::new(210e9),
        shear_modulus: Pascals::new(81e9),
        yield_strength: Pascals::new(355e6),
        length: m(length),
        shape: 1.0,
    };
    let long = beam(ipe, 6.0);
    assert!(near(long.plastic().value(), 78.3e3, 5e-3), "{}", long.plastic().value());
    for (length, critical, share) in [(6.0, 22.91e3, 0.2574), (3.0, 53.25e3, 0.5220)] {
        let b = beam(ipe, length);
        println!("{length} m: {:.0} N·m, {:.3}", b.critical().value(), b.reduction(Curve::A));
        assert!(near(b.critical().value(), critical, 0.01) && near(b.reduction(Curve::A), share, 0.01));
    }
    assert!(beam(ipe, 1.0).reduction(Curve::A) > 0.9);
    let tall = Profile::Box { height: m(0.2), width: m(0.1), wall: m(0.005), corner: m(0.0) };
    assert!(beam(tall, 6.0).reduction(Curve::A) > 0.9);
    // Rolled over it carries what its weak axis does, 15.8 kN·m flat on its side.
    let tipped = long.resistance(Curve::A);
    let flat = long.after_tipping(Radians::new(core::f64::consts::FRAC_PI_2), tipped);
    assert!(long.after_tipping(Radians::new(0.1), tipped) == tipped && near(flat.value(), 15.8e3, 0.01));
}

/// EN 1993-1-5 §4.4 by hand: a 250 × 250 × 6.3 mm box in S355 has walls of slenderness 0.815, which keep 0.896 of their
/// width: 55.2 cm² of its 61.4. The jib's stocky tube keeps all of it.
#[test]
fn thin_walls_ripple_and_leave_the_corners_to_carry() {
    let m = Meters::new;
    let fy = Pascals::new(355e6);
    let boxed = Profile::Box { height: m(0.25), width: m(0.25), wall: m(0.0063), corner: m(0.0) };
    let share = effective_width(m(0.2374), m(0.0063), Held::BothEdges, fy);
    println!("{share}, {:?} of {:?}", boxed.pressed(fy).area, boxed.properties().area);
    assert!(near(share, 0.896, 2e-3) && near(boxed.pressed(fy).area.value(), 55.2e-4, 3e-3));
    assert!(effective_width(m(0.1), m(0.004), Held::OneEdge, fy) < 0.7);
    let tube = Profile::Tube { diameter: m(0.0761), wall: m(0.005) };
    assert_eq!(tube.pressed(fy), tube.properties());
}
