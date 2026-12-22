//! The rest of §4's joints by hand: a bolt in tension and shear, bearing, a pin lug, a rivet, a spot weld and a bond.

use kn_units::{Kelvin, Meters, Newtons, Pascals, SquareMeters};

use super::{Across, Along, Bearing, Bolt, Bond, Clamp, Lug, Rivet, SpotWeld};

/// `a` within `tolerance` (a fraction) of `b`.
fn near(a: f64, b: f64, tolerance: f64) -> bool {
    (a / b - 1.0).abs() <= tolerance
}

/// STR-04's M12 class 10.9 bolt at 61.4 kN.
fn clamp() -> Clamp {
    let bolt = Bolt {
        pitch: Meters::new(1.75e-3),
        pitch_diameter: Meters::new(10.863e-3),
        stress_area: SquareMeters::new(84.3e-6),
        head_radius: Meters::new(7.525e-3),
        thread_friction: 0.14,
        head_friction: 0.14,
        ultimate: Pascals::new(1_040e6),
        shear_factor: 0.5,
    };
    Clamp { bolt, preload: Newtons::new(61.4e3), faying_friction: 0.30, surfaces: 1 }
}

/// STR-04's bolt under 30 kN of tension with Φ_n 0.2 (VDI 2230 §5.2): F_K = 61.4 − 0.8 × 30 = 37.4 kN, F_S = 61.4 +
/// 0.2 × 30 = 67.4 kN, slip at 0.30 × 37.4 = 11.22 kN; it gapes at 61.4 / 0.8 = 76.75 kN and then carries the load
/// whole; it breaks in tension at 84.3 mm² × 1,040 MPa = 87.672 kN. With 20 kN of shear and 40 kN of tension, EN
/// 1993-1-8's interaction is 20 / 43.836 + 40 / (1.4 × 87.672) = 0.78214. Exact to 1e-9.
#[test]
fn a_bolt_in_tension_shares_its_load_until_the_joint_gapes() {
    let c = clamp();
    let a = Newtons::new(30e3);
    assert!(near(c.clamping(a, 0.2).value(), 37.4e3, 1e-9));
    assert!(near(c.bolt_force(a, 0.2).value(), 67.4e3, 1e-9));
    assert!(near(c.slip_under(a, 0.2).value(), 11.22e3, 1e-9));
    assert!(near(c.gaping(0.2).value(), 76.75e3, 1e-9));
    assert!(near(c.bolt_force(Newtons::new(80e3), 0.2).value(), 80e3, 1e-12), "gaped: the bolt carries it whole");
    assert!(c.slip_under(Newtons::new(80e3), 0.2).value() == 0.0);
    assert!(near(c.tensile_break().value(), 87.672e3, 1e-9));
    assert!(near(c.interaction(Newtons::new(20e3), Newtons::new(40e3)), 0.782_136, 1e-6));
    assert!(c.interaction(Newtons::new(0.0), Newtons::new(90e3)) > 1.0, "pure tension past A_s f_ub breaks it");
}

/// EN 1993-1-8 table 3.4: the M12 bolt (d₀ 13 mm, f_ub 1,040 MPa) on a 10 mm S355 plate (f_u 470 MPa). At the end and
/// edge (e₁ 25, e₂ 20 mm): α_b = 25/39, k₁ = 2.5, F_b = 90.385 kN. Inside (p₁ 40, p₂ 35 mm): α_b = 40/39 − ¼,
/// k₁ = 2.0692, F_b = 90.521 kN. Exact to 1e-9.
#[test]
fn a_plate_bearing_on_a_bolt_at_its_end_and_inside() {
    let plate = |along, across| Bearing {
        diameter: Meters::new(12e-3),
        hole: Meters::new(13e-3),
        thickness: Meters::new(10e-3),
        plate_ultimate: Pascals::new(470e6),
        bolt_ultimate: Pascals::new(1_040e6),
        along,
        across,
    };
    let end = plate(Along::End(Meters::new(25e-3)), Across::Edge(Meters::new(20e-3)));
    assert!(near(end.breaking_force().value(), 90_384.615_384_6, 1e-9), "{}", end.breaking_force().value());
    let inner = plate(Along::Inner(Meters::new(40e-3)), Across::Inner(Meters::new(35e-3)));
    assert!(near(inner.breaking_force().value(), 90_520.887_574, 1e-9), "{}", inner.breaking_force().value());
}

/// ASME BTH-1 §3-3.3, nominal: a 50 mm pin in a 52 mm hole through a 20 mm S355 plate (f_y 355, f_u 470 MPa), 40 mm
/// beside the hole and 40 mm beyond it. C_r = 0.924466, b_eff = 36.2287 mm (the 0.6 (f_u/f_y) √(D_h/b) b limit);
/// net tension 629.65 kN, single plane 563.49 kN, tear-out 656.87 kN (φ = 52.885°), bearing 639.0 kN; it breaks
/// beyond the hole at 563.49 kN. Within 1e-6.
#[test]
fn a_pin_lug_breaks_at_its_weakest_limit_state() {
    let lug = Lug {
        pin: Meters::new(0.050),
        hole: Meters::new(0.052),
        thickness: Meters::new(0.020),
        width: Meters::new(0.040),
        end: Meters::new(0.040),
        yield_strength: Pascals::new(355e6),
        ultimate: Pascals::new(470e6),
    };
    assert!(near(lug.fit(), 0.924_465_66, 1e-6));
    assert!(near(lug.effective_width().value(), 0.036_228_67, 1e-6));
    let s = lug.strength();
    assert!(near(s.net_tension.value(), 629_652.68, 1e-6), "{s:?}");
    assert!(near(s.single_plane.value(), 563_494.42, 1e-6), "{s:?}");
    assert!(near(s.tear_out.value(), 656_874.12, 1e-6), "{s:?}");
    assert!(near(s.bearing.value(), 639_000.0, 1e-9), "{s:?}");
    assert_eq!(s.least(), s.single_plane);
}

/// A 4.8 mm rivet (τ_u 260 MPa) through a 1.6 mm sheet (F_bru 800 MPa): single shear π 4.8²/4 × 260 = 4.7048 kN
/// against bearing 4.8 × 1.6 × 800 = 6.144 kN, so it shears; in double shear (9.4097 kN) the sheet tears first.
#[test]
fn a_rivet_shears_or_tears_its_sheet() {
    let one = Rivet {
        diameter: Meters::new(4.8e-3),
        planes: 1,
        shear_ultimate: Pascals::new(260e6),
        sheet: Meters::new(1.6e-3),
        bearing_ultimate: Pascals::new(800e6),
    };
    assert!(near(one.breaking_force().value(), 4_704.849_158, 1e-9));
    let two = Rivet { planes: 2, ..one };
    assert!(near(two.shear_off().value(), 9_409.698_316, 1e-9));
    assert!(near(two.breaking_force().value(), 6_144.0, 1e-9));
}

/// The quadratic criterion: a spot weld (F_s,u 10 kN, F_n,u 4 kN) under 3 kN of shear and 2 kN of peel is at
/// √(0.3² + 0.5²) = 0.58310; peel alone breaks it at 4 kN, and pushing the sheets together takes nothing. A bond of
/// 100 cm² (τ_u 10 MPa, σ_p,u 2 MPa) under 60 kN of shear and 10 kN of peel is at √(0.6² + 0.5²) = 0.78102.
#[test]
fn spot_welds_and_bonds_give_to_peel_and_shear_together() {
    let spot = SpotWeld { shear_ultimate: Newtons::new(10e3), peel_ultimate: Newtons::new(4e3) };
    assert!(near(spot.utilisation(Newtons::new(3e3), Newtons::new(2e3)), 0.583_095_189, 1e-9));
    assert!(near(spot.utilisation(Newtons::new(0.0), Newtons::new(4e3)), 1.0, 1e-12));
    assert!(near(spot.utilisation(Newtons::new(3e3), Newtons::new(-5e3)), 0.3, 1e-12));
    let bond =
        Bond { area: SquareMeters::new(0.01), shear_ultimate: Pascals::new(10e6), peel_ultimate: Pascals::new(2e6) };
    assert!(near(bond.utilisation(Newtons::new(60e3), Newtons::new(10e3)), 0.781_024_968, 1e-9));
    // At its glue's glass transition it holds 0.55 of that; 30 K past it, a tenth.
    let glass = Kelvin::new(373.15).unwrap();
    let hot = |k: f64| bond.at(Kelvin::new(373.15 + k).unwrap(), glass).shear_ultimate.value() / 10e6;
    assert!(near(hot(0.0), 0.55, 1e-12) && hot(-40.0) > 0.99 && hot(30.0) < 0.11, "{}", hot(30.0));
}
