//! The profiles' properties against the steel tables and STR-01's hand values.

use kn_units::{Meters, NewtonMeters, Newtons};

use super::Profile;

/// Millimetres.
fn mm(x: f64) -> Meters {
    Meters::new(x * 1e-3)
}

/// `a` within `tolerance` (a fraction) of `b`.
fn near(a: f64, b: f64, tolerance: f64) -> bool {
    (a / b - 1.0).abs() <= tolerance
}

/// IPE 200 (EN 10365): 200 × 100 × 5.6 × 8.5, r 12. The tables give A 28.48 cm², I_y 1,943 cm⁴, W_pl,y 220.6 cm³,
/// I_z 142.4 cm⁴, W_pl,z 44.61 cm³, I_t 6.98 cm⁴ and I_w 12.99 × 10³ cm⁶; all within 0.3 %.
#[test]
fn an_ipe_200_matches_the_tables() {
    let p = Profile::I { depth: mm(200.0), width: mm(100.0), web: mm(5.6), flange: mm(8.5), root: mm(12.0) };
    let q = p.properties();
    let cases = [
        (q.area.value() * 1e4, 28.48),
        (q.major.second_moment.value() * 1e8, 1_943.0),
        (q.major.plastic.value() * 1e6, 220.6),
        (q.minor.second_moment.value() * 1e8, 142.4),
        (q.minor.plastic.value() * 1e6, 44.61),
        (q.torsion.value() * 1e8, 6.98),
        (q.warping.value() * 1e12 / 1e3, 12.99),
    ];
    for (k, (got, table)) in cases.into_iter().enumerate() {
        assert!(near(got, table, 3e-3), "property {k}: {got} against {table}");
    }
}

/// STR-01: IPE 200 under N = 100 kN and M_y = 50 kN·m. Gere and Goodno with the design's A = 28.5 cm² and I_y = 1,943
/// cm⁴: σ_N = 35.09 MPa, σ_b = 257.33 MPa, σ_max = 292.42 MPa, 82.37 % of S355's yield; within 0.1 % from the
/// profile's own properties.
#[test]
fn str_01_axial_and_bending_on_an_ipe_200() {
    let p = Profile::I { depth: mm(200.0), width: mm(100.0), web: mm(5.6), flange: mm(8.5), root: mm(12.0) };
    let q = p.properties();
    let sigma = q.fibre_stress(Newtons::new(100e3), NewtonMeters::new(50e3), NewtonMeters::new(0.0)).value();
    assert!(near(sigma, 292.42e6, 1e-3), "σ_max {sigma}");
    assert!(near(sigma / 355e6, 0.8237, 1e-3), "{} of yield", sigma / 355e6);
}

/// STR-02's section: SHS 100 × 100 × 5, sharp, as the design gives it: W_el 57.32 cm³ and W_pl 67.75 cm³, so with
/// f_y 355 MPa M_y = 20.35 kN·m and M_p = 24.05 kN·m (shape factor 1.182); within 0.1 %. Cold-formed (r_o = 2t,
/// EN 10219-2): I 271 cm⁴, W_el 54.2 cm³, W_pl 64.6 cm³, I_t 441 cm⁴ from the tables, within 0.3 %.
#[test]
fn a_square_hollow_section_sharp_and_cold_formed() {
    let sharp = Profile::Box { height: mm(100.0), width: mm(100.0), wall: mm(5.0), corner: mm(0.0) }.properties();
    let (my, mp) = (sharp.major.elastic.value() * 355e6, sharp.major.plastic.value() * 355e6);
    assert!(near(my, 20.35e3, 1e-3) && near(mp, 24.05e3, 1e-3), "M_y {my}, M_p {mp}");
    assert!(near(mp / my, 1.182, 1e-3), "shape factor {}", mp / my);
    let formed = Profile::Box { height: mm(100.0), width: mm(100.0), wall: mm(5.0), corner: mm(10.0) }.properties();
    let cases = [
        (formed.major.second_moment.value() * 1e8, 271.0),
        (formed.major.elastic.value() * 1e6, 54.2),
        (formed.major.plastic.value() * 1e6, 64.6),
        (formed.torsion.value() * 1e8, 441.0),
    ];
    for (k, (got, table)) in cases.into_iter().enumerate() {
        assert!(near(got, table, 3e-3), "property {k}: {got} against {table}");
    }
}

/// STR-03's section: CHS 60.3 × 3.2 has A = 5.740 cm² and I = 23.468 cm⁴ (by hand), to 1e-3.
#[test]
fn a_tube_by_hand() {
    let q = Profile::Tube { diameter: mm(60.3), wall: mm(3.2) }.properties();
    assert!(near(q.area.value() * 1e4, 5.740, 1e-3), "A {}", q.area.value());
    assert!(near(q.major.second_moment.value() * 1e8, 23.468, 1e-3), "I {}", q.major.second_moment.value());
}
