//! The pendulum, the polygon and PER-02 on the reduced model.

use kn_math::DVec3;
use kn_person_body::{Build, Layout};
use kn_units::{Kilograms, Meters, MetersPerSecond, Seconds};

use super::*;

fn stance() -> Stance {
    Stance::of(&Layout::standing(Build::REFERENCE))
}

/// §2.1's ω₀: 3.1585 rad/s at z_c = 0.983 m.
#[test]
fn omega_at_design_height() {
    assert!((omega(G, 0.983) - 3.1585).abs() < 1e-4);
    assert!((omega(G, 0.1) - omega(G, LOWEST_HEIGHT)).abs() < 1e-15);
}

/// The pendulum's exact step keeps `ξ̇ = ω (ξ − p)`: the capture point moves by `(ξ − p)(e^{ωt} − 1)`.
#[test]
fn capture_point_diverges_exactly() {
    let w = omega(G, 0.98);
    let mut p = Pendulum { x: DVec3::new(0.05, 0.0, 0.0), v: DVec3::new(0.2, 0.0, 0.0), omega: w };
    let xi0 = p.capture_point().x;
    for _ in 0..240 {
        p.advance(DVec3::ZERO, Seconds::new(1.0 / 240.0));
    }
    let expect = xi0 * w.exp();
    assert!((p.capture_point().x - expect).abs() < 1e-12 * expect.abs().max(1.0));
}

/// A square sole's hull, its inside and its nearest points; a line (a rung) and a point (a toe).
#[test]
fn support_polygon() {
    let pts = [
        DVec3::new(0.0, 0.0, 0.0),
        DVec3::new(0.2, 0.0, 0.0),
        DVec3::new(0.2, 0.0, 0.1),
        DVec3::new(0.0, 0.0, 0.1),
        DVec3::new(0.1, 0.0, 0.05),
        DVec3::new(0.2, 0.0, 0.0),
    ];
    let s = SupportPolygon::hull(&pts);
    assert_eq!(s.vertices().len(), 4);
    assert!(s.contains(DVec3::new(0.1, 3.0, 0.05)));
    assert!(!s.contains(DVec3::new(0.3, 0.0, 0.05)));
    assert!((s.project(DVec3::new(0.3, 0.0, 0.05)) - DVec3::new(0.2, 0.0, 0.05)).length() < 1e-15);
    assert!((s.distance_outside(DVec3::new(0.1, 0.0, -0.2)) - 0.2).abs() < 1e-15);
    let line = SupportPolygon::hull(&[DVec3::new(0.0, 0.0, -0.05), DVec3::new(0.0, 0.0, 0.05)]);
    assert_eq!(line.project(DVec3::new(0.1, 0.0, 0.2)), DVec3::new(0.0, 0.0, 0.05));
    let point = SupportPolygon::hull(&[DVec3::new(0.1, 0.0, 0.0)]);
    assert_eq!(point.project(DVec3::new(1.0, 0.0, 1.0)), DVec3::new(0.1, 0.0, 0.0));
    // The same points in another order give the same hull.
    let mut rev = pts;
    rev.reverse();
    assert_eq!(SupportPolygon::hull(&rev), s);
}

/// The ZMP law decays the capture point's error at `ω k`; and a stopping capture step lands on the capture point
/// carried forward, a walking one `v T / (e^{ωT} − 1)` short of it.
#[test]
fn zmp_and_steps() {
    let sole = SupportPolygon::hull(&[
        DVec3::new(-0.05, 0.0, -0.05),
        DVec3::new(0.2, 0.0, -0.05),
        DVec3::new(0.2, 0.0, 0.05),
        DVec3::new(-0.05, 0.0, 0.05),
    ]);
    let (raw, p) = zmp_target(DVec3::new(0.1, 0.0, 0.0), DVec3::ZERO, DVec3::ZERO, 3.0, 2.0, &sole);
    assert!((raw.x - 0.3).abs() < 1e-15 && (p.x - 0.2).abs() < 1e-15);
    let w = 3.1585;
    let land = capture_step(DVec3::new(0.3, 0.0, 0.0), DVec3::new(0.17, 0.0, 0.0), w, Seconds::new(0.3), DVec3::ZERO);
    assert!((land.x - (0.17 + 0.13 * (w * 0.3).exp())).abs() < 1e-12);
    let b = walk_offset(DVec3::new(1.4, 0.0, 0.0), w, Seconds::new(0.5));
    assert!((b.x + 1.4 * 0.5 / ((w * 0.5).exp() - 1.0)).abs() < 1e-15);
    assert_eq!(walk_offset(DVec3::ZERO, w, Seconds::new(0.5)), DVec3::ZERO);
}

/// PER-02 (a): 25 N·s at the pelvis of the 80 kg person: no step.
#[test]
fn per02a_small_push_no_step() {
    let s = stance();
    let out = push_recovery(&s, MetersPerSecond::new(25.0 / s.mass.value()));
    assert_eq!((out.steps, out.fell), (0, false), "{out:?}");
    assert!(out.settled.is_some());
}

/// PER-02 (b): 80 N·s: one capture step, landing on the capture point within 0.05 m, and no fall.
#[test]
fn per02b_one_capture_step() {
    let s = stance();
    let out = push_recovery(&s, MetersPerSecond::new(80.0 / s.mass.value()));
    assert_eq!((out.steps, out.fell), (1, false), "{out:?}");
    assert!(out.landing_error <= 0.05, "{out:?}");
}

/// PER-02 (c): 200 N·s: a fall (the protective fall and getting up are the full body's, `kn-couple-person`).
#[test]
fn per02c_large_push_falls() {
    let s = stance();
    assert!(push_recovery(&s, MetersPerSecond::new(200.0 / s.mass.value())).fell);
}

/// PER-02 (d): the largest push recovered with the feet in place, ankle and hip, is Δv 0.45–0.55 m/s; just above it
/// the model steps, just below it does not.
#[test]
fn per02d_feet_in_place_limit() {
    let s = stance();
    let dv = s.feet_in_place_limit();
    assert!((0.45..=0.55).contains(&dv), "{dv}");
    assert!(s.hip_margin() > 0.02 && s.hip_margin() < 0.06, "{}", s.hip_margin());
    assert_eq!(push_recovery(&s, MetersPerSecond::new(dv - 0.01)).steps, 0);
    assert_eq!(push_recovery(&s, MetersPerSecond::new(dv + 0.01)).steps, 1);
}

/// PER-02 (e): the largest lean recovered with one step lies within 3° of the published young-adult means: 32.5°
/// for men (the reference build) and 30.7° for women (ANSUR II's female mean, 1.63 m and 62 kg).
#[test]
fn per02e_lean_and_release() {
    let men = lean_release_limit(&stance()).value().to_degrees();
    assert!((men - 32.5).abs() <= 3.0, "{men}");
    let women = Build::new(Meters::new(1.63), Kilograms::new(62.0)).unwrap();
    let women = lean_release_limit(&Stance::of(&Layout::standing(women))).value().to_degrees();
    assert!((women - 30.7).abs() <= 3.0, "{women}");
}
