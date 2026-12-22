use kn_units::{Meters, Newtons, Radians};

use super::{Construction, Crown, half_length, rolling_radius, seat};

/// The lowest point of a torus (centre circle `rc`, tube `rb`) whose wheel plane leans `g` toward `+y`, found by
/// nested ternary searches over the wheel angle `θ` and the tube angle `β`: `(y, z)` from the hub. Nothing of the
/// closed form.
fn lowest(rc: f64, rb: f64, g: f64) -> (f64, f64) {
    let (sg, cg) = (libm::sin(g), libm::cos(g));
    // In-plane up u = (0, sin γ, cos γ); axle n = (0, cos γ, −sin γ); forward x.
    let point = |t: f64, b: f64| {
        let (st, ct) = (libm::sin(t), libm::cos(t));
        // c(θ) = R_c (sin θ x̂ − cos θ û), ĉ = c / R_c.
        let (cx, cy, cz) = (rc * st, -rc * ct * sg, -rc * ct * cg);
        let (hx, hy, hz) = (st, -ct * sg, -ct * cg);
        let (cb, sb) = (libm::cos(b), libm::sin(b));
        (cx + rb * cb * hx, cy + rb * (cb * hy + sb * cg), cz + rb * (cb * hz - sb * sg))
    };
    let ternary = |f: &dyn Fn(f64) -> f64, mut lo: f64, mut hi: f64| {
        for _ in 0..200 {
            let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if f(m1) < f(m2) { hi = m2 } else { lo = m1 }
        }
        0.5 * (lo + hi)
    };
    let best_b = |t: f64| ternary(&|b| point(t, b).2, -1.5, 1.5);
    let t = ternary(&|t| point(t, best_b(t)).2, -0.5, 0.5);
    let p = point(t, best_b(t));
    (p.1, p.2)
}

#[test]
fn ty_c1_the_cambered_crown_against_the_torus_searched() {
    // A 205/55R16 with a crown of 0.8 W: camber 0–15° on a flat road, hand values within 1e-6.
    let crown =
        Crown { free_radius: Meters::new(0.316), crown_radius: Meters::new(0.164), tread_width: Meters::new(0.17) };
    let (rb, rc) = (0.164, 0.316 - 0.164);
    let (d, fz) = (0.019, 4000.0);
    for deg in 0..=15 {
        let g = f64::from(deg).to_radians();
        let c = crown.cambered(Radians::new(g), Meters::new(d), Newtons::new(fz));
        let (y, z) = lowest(rc, rb, g);
        assert!((c.hub_height.value() - (-z - d)).abs() < 1e-6, "{deg}°: hub {}", c.hub_height);
        assert!((c.from_hub.value() - y).abs() < 1e-6, "{deg}°: contact {} against {y}", c.from_hub);
        // The wheel plane meets the road at hub height × tan γ from the hub's foot, away from the lean.
        let line = -(-z - d) * libm::tan(g);
        assert!((c.shift.value() - (y - line)).abs() < 1e-6);
        assert!((c.overturning.value() + fz * (y - line)).abs() < 1e-6 * fz);
    }
}

#[test]
fn the_load_spreads_across_the_tread_and_follows_the_camber() {
    let crown =
        Crown { free_radius: Meters::new(0.316), crown_radius: Meters::new(0.164), tread_width: Meters::new(0.17) };
    let d = Meters::new(0.019);
    // Upright: half on each half of the tread, centred (issue #107's rigid cylinder put 0.965 on one edge).
    let up = crown.lateral_load(Radians::new(0.0), d);
    assert!((up.shares[0] - 0.5).abs() < 1e-12 && up.centre.value().abs() < 1e-12);
    // The patch is 2 √(2 r_b δ − δ²) wide, inside the 0.17 m tread.
    let w = 2.0 * libm::sqrt(2.0 * 0.164 * 0.019 - 0.019 * 0.019);
    assert!((up.width.value() - w).abs() < 1e-12);
    // 1 mrad (the core's round-contact limit): still half and half within 0.01.
    let tilt = crown.lateral_load(Radians::new(1e-3), d);
    assert!((tilt.shares[0] - 0.5).abs() < 0.01);
    // While the patch lies inside the tread, its centroid is at tube angle γ: r_b γ along the crown.
    let g = 1f64.to_radians();
    let lean = crown.lateral_load(Radians::new(g), d);
    assert!((lean.centre.value() - 0.164 * g).abs() < 1e-12 && lean.shares[1] > lean.shares[0]);
    // Unloaded, nothing.
    assert_eq!(crown.lateral_load(Radians::new(0.0), Meters::new(0.0)).shares, [0.0; 2]);
}

#[test]
fn half_length_and_rolling_radius_by_hand() {
    let (r, d) = (Meters::new(0.316), Meters::new(0.019));
    let a = half_length(r, d, Construction::Radial).value();
    assert!((a - libm::sqrt(0.316 * 0.019 - 0.019 * 0.019)).abs() < 1e-15);
    assert!((half_length(r, d, Construction::Bias).value() - 0.92 * a).abs() < 1e-15);
    assert!(
        (rolling_radius(r, d, Meters::new(0.2), Construction::Radial).value() - (0.316 - 0.019 / 3.0)).abs() < 1e-15
    );
    assert!((rolling_radius(r, d, Meters::new(0.2), Construction::Bias).value() - (0.316 - 0.0095)).abs() < 1e-15);
    assert_eq!(rolling_radius(r, Meters::new(0.5), Meters::new(0.2), Construction::Radial).value(), 0.2);
}

/// The load's arc on the rim: its shares sum to 1, fall off evenly either way from the patch's line as the cosine's
/// integrals do, and stop at 40°.
#[test]
fn the_rim_takes_the_load_over_eighty_degrees() {
    let arc = seat::<8>();
    assert!((arc.iter().map(|p| p.1).sum::<f64>() - 1.0).abs() < 1e-15);
    for k in 0..4 {
        let (a, b) = (arc[k], arc[7 - k]);
        assert!((a.0.value() + b.0.value()).abs() < 1e-15 && (a.1 - b.1).abs() < 1e-15);
        assert!(k == 0 || a.1 > arc[k - 1].1);
    }
    // The outermost eighth, 30° to 40°: ½ (1 − sin 67.5°).
    assert!((arc[7].1 - 0.5 * (1.0 - libm::sin(67.5_f64.to_radians()))).abs() < 1e-15);
    assert!((arc[7].0.value() - 35_f64.to_radians()).abs() < 1e-15);
}
