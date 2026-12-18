//! STR-04 and STR-05 by hand.

use kn_units::{Meters, Newtons, Pascals, SquareMeters};

use super::{Bolt, Bolted, Clamp, Fillet};

/// `a` within `tolerance` (a fraction) of `b`.
fn near(a: f64, b: f64, tolerance: f64) -> bool {
    (a / b - 1.0).abs() <= tolerance
}

/// STR-04: an M12 class 10.9 bolt (P 1.75 mm, d₂ 10.863 mm, A_s 84.3 mm², r_km 7.525 mm, μ_G = μ_K = 0.14) preloaded
/// to 61.4 kN: VDI 2230-1 gives M_A = 135.70 N·m; one faying surface at μ 0.30 slips at 18.42 kN; the bolt shears
/// off through its threads at 0.50 × 1,040 MPa × 84.3 mm² = 43.84 kN. All within 0.5 %.
#[test]
fn str_04_an_m12_bolt_tightened_slipped_and_sheared() {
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
    let preload = Newtons::new(61.4e3);
    assert!(near(bolt.torque(preload).value(), 135.70, 5e-3), "M_A {}", bolt.torque(preload).value());
    let clamp = Clamp { bolt, preload, faying_friction: 0.30, surfaces: 1 };
    assert!(near(clamp.slip().value(), 18.42e3, 5e-3), "slip {}", clamp.slip().value());
    assert!(near(bolt.shear_off().value(), 43.84e3, 5e-3), "shear-off {}", bolt.shear_off().value());
    let states = [10e3, 30e3, 50e3].map(|f| clamp.state(Newtons::new(f)));
    assert_eq!(states, [Bolted::Held, Bolted::Slipped, Bolted::Broken]);
}

/// STR-05: a 6 mm throat, 100 mm long, S355 (β_w 0.90, f_u 470 MPa), 120 kN across it: σ⊥ = τ⊥ = 141.42 MPa and
/// σ_eq = 282.84 MPa; it breaks at σ_eq = 522.22 MPa, 221.56 kN. Within 0.2 %.
#[test]
fn str_05_a_fillet_welds_throat() {
    let weld =
        Fillet { throat: Meters::new(6e-3), length: Meters::new(0.1), ultimate: Pascals::new(470e6), correlation: 0.9 };
    let t = weld.throat(Newtons::new(120e3), Newtons::new(0.0));
    assert!(near(t.normal.value(), 141.42e6, 2e-3) && near(t.across.value(), 141.42e6, 2e-3), "{t:?}");
    assert!(near(t.equivalent.value(), 282.84e6, 2e-3), "σ_eq {}", t.equivalent.value());
    assert!(near(weld.breaking_force().value(), 221.56e3, 2e-3), "F_u {}", weld.breaking_force().value());
}

/// STR-11: a sharp SHS 100 × 100 × 5 S355 cantilever, 1 m, welded all round at its root by a fillet of throat 3, 4, 5
/// or 6 mm (β_w 0.9, f_u 470 MPa), loaded at its tip. The design's research breaks the weld at 14.72, 19.63, 24.54 and
/// 29.45 kN; within 0.5 %. The member first yields at 20.35 kN and is a hinge at 24.05 kN, so the 3 and 4 mm welds
/// break before it yields and the 5 mm weld after its hinge.
#[test]
fn str_11_a_root_seam_against_the_members_yield() {
    use super::{Outline, Seam};
    use crate::{JointLoad, Profile};
    let q = Profile::Box {
        height: Meters::new(0.1),
        width: Meters::new(0.1),
        wall: Meters::new(0.005),
        corner: Meters::new(0.0),
    }
    .properties();
    let (first_yield, hinge) = (q.major.elastic.value() * 355e6, q.major.plastic.value() * 355e6);
    let expected = [14.72e3, 19.63e3, 24.54e3, 29.45e3];
    for (throat, breaks) in [3e-3, 4e-3, 5e-3, 6e-3].into_iter().zip(expected) {
        let seam = Seam {
            throat: Meters::new(throat),
            outline: Outline::Box { y: Meters::new(0.1), z: Meters::new(0.1) },
            ultimate: Pascals::new(470e6),
            correlation: 0.9,
        };
        // A tip load P on a 1 m arm: shear P along y and the moment P about z at the root.
        let unit = seam.throat(&JointLoad { force: kn_math::DVec3::Y, moment: kn_math::DVec3::Z }).utilisation;
        let p = 1.0 / unit;
        assert!(near(p, breaks, 5e-3), "{throat} m throat breaks at {p} N, not {breaks}");
        let order = (p < first_yield, p > hinge);
        let wanted = if throat < 4.5e-3 { (true, false) } else { (false, true) };
        assert_eq!(order, wanted, "{throat} m throat at {p} N");
    }
}
