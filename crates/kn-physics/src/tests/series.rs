//! Series rows (`ExternalKind::Series`; `kn-constraint`'s `series.rs`): a tangential contact's carcass spring and
//! damper in series with its tread's damper, bounded, and two sharing a friction ellipse, each against its hand
//! calculation on a free 0.2 m steel cube (62.8 kg) carrying the rows through its centre.

use kn_math::DVec3;

use crate::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};

/// A world with `gravity` and one free cube at rest at 5 m up, moving at `velocity`: the world, the cube and its mass.
fn cube(gravity: DVec3, velocity: DVec3) -> (World, BodyId, f64) {
    let mut w = World::new(Settings { gravity, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let m = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * 5.0));
    desc.velocity = velocity;
    let body = w.add_body(&desc).unwrap();
    (w, body, m)
}

/// A row on the cube along `axis` through its centre.
fn on(w: &mut World, body: BodyId, axis: DVec3, kind: ExternalKind) -> ExternalRowId {
    let point = w.pose(body).unwrap().position;
    w.add_external_row(&[RowSide::Body { body, force: axis, point, moment: DVec3::ZERO }], kind).unwrap()
}

/// A series row of carcass `k` and a critical damper for the cube's mass `m`, its tread stuck, capped at `cap`.
fn carcass(k: f64, m: f64, cap: f64) -> ExternalKind {
    ExternalKind::Series { stiffness: k, damping: 2.0 * (k * m).sqrt(), deflection: 0.0, tread: 0.0, cap }
}

/// The tread's damper alone (no carcass: a rail wheel's creep, `c = G a b C₁₁ / V`) of `c` = `25 m / h` slows the cube
/// by backward Euler, `v₁ = v₀ / (1 + h c / m)` a step, its force `−c v₁`, never overshooting. To 1e-9.
#[test]
fn a_tread_damper_alone_slows_by_backward_euler() {
    let (mut w, body, m) = cube(DVec3::ZERO, DVec3::X * 3.0);
    let h = w.settings().step.value();
    let c = 25.0 * m / h;
    let kind = ExternalKind::Series { stiffness: 0.0, damping: 0.0, deflection: 0.0, tread: 1.0 / c, cap: 1e12 };
    let row = on(&mut w, body, DVec3::X, kind);
    let mut v = 3.0;
    for k in 0..5 {
        w.step();
        v /= 1.0 + h * c / m;
        let now = w.velocity(body).unwrap().0.x;
        assert!((now - v).abs() < 1e-9, "step {k}: {now} against {v}");
        let force = w.external_row_force(row).unwrap();
        assert!((force + c * v).abs() < 1e-9 * c, "step {k}: {force} against {}", -c * v);
    }
}

/// The carcass alone (the tread stuck) holds the cube under its weight: after 2 s its force is `m g`, its deflection
/// `−m g / k`, and the cube stands still, not creeping; with a tread damper of compliance `τ` in series it creeps at
/// the tread's steady slip, `−m g τ` (`τ` 1e-4, so 0.062 m/s, above the sleep speed: at 1e-6 the cube fell asleep
/// creeping 0.6 mm/s). To 1e-9.
#[test]
fn a_carcass_holds_without_creep_and_a_tread_creeps_at_its_slip() {
    for tau in [0.0, 1e-4] {
        let (mut w, body, m) = cube(DVec3::Y * -9.81, DVec3::ZERO);
        let g = 9.81;
        let k = 1e6;
        let ExternalKind::Series { stiffness, damping, deflection, cap, .. } = carcass(k, m, 1e9) else { return };
        let kind = ExternalKind::Series { stiffness, damping, deflection, tread: tau, cap };
        let row = on(&mut w, body, DVec3::Y, kind);
        for _ in 0..480 {
            w.step();
        }
        let force = w.external_row_force(row).unwrap();
        assert!((force - m * g).abs() < 1e-9 * m * g, "τ {tau}: force {force} against {}", m * g);
        let bend = w.external_row_position(row).unwrap();
        assert!((bend + m * g / k).abs() < 1e-9, "τ {tau}: deflection {bend} against {}", -m * g / k);
        let speed = w.velocity(body).unwrap().0.y;
        assert!((speed + m * g * tau).abs() < 1e-9, "τ {tau}: rate {speed} against {}", -m * g * tau);
        if tau == 0.0 {
            let before = w.pose(body).unwrap().position.y;
            for _ in 0..240 {
                w.step();
            }
            let after = w.pose(body).unwrap().position.y;
            assert!((after - before).abs() < 1e-12, "crept {} m in 1 s", after - before);
        }
    }
}

/// Pushed past its cap `C` by a steady `P` = `2 C`, the cube slips: the row carries `−C` and the cube gains
/// `h (P − C) / m` a step. To 1e-9.
#[test]
fn a_series_row_slips_at_its_cap() {
    let (mut w, body, m) = cube(DVec3::ZERO, DVec3::ZERO);
    let h = w.settings().step.value();
    let cap = 400.0;
    let row = on(&mut w, body, DVec3::X, carcass(1e6, m, cap));
    let push = 2.0 * cap;
    let mut last = 0.0;
    for k in 0..240 {
        let at = w.pose(body).unwrap().position;
        w.apply_force(body, DVec3::X * push, at);
        w.step();
        let v = w.velocity(body).unwrap().0.x;
        if k >= 120 {
            let force = w.external_row_force(row).unwrap();
            assert!((force + cap).abs() < 1e-9 * cap, "step {k}: {force} against {}", -cap);
            let gain = v - last;
            let want = h * (push - cap) / m;
            assert!((gain - want).abs() < 1e-9, "step {k}: gained {gain} against {want}");
        }
        last = v;
    }
}

/// Two paired rows, along x (cap `a`) and z (cap `b`), pushed past what the ellipse holds: the forces lie on the
/// ellipse `(F_x / a)² + (F_z / b)² = 1`, not on the box's corner (where it would read 2); and for equal caps pushed
/// along the diagonal they oppose the push, each `−a / √2`. To 1e-9.
#[test]
fn paired_rows_share_one_friction_ellipse() {
    for (a, b, push) in
        [(400.0, 400.0, DVec3::new(1000.0, 0.0, 1000.0)), (600.0, 300.0, DVec3::new(1500.0, 0.0, 400.0))]
    {
        let (mut w, body, m) = cube(DVec3::ZERO, DVec3::ZERO);
        let x = on(&mut w, body, DVec3::X, carcass(1e6, m, a));
        let z = on(&mut w, body, DVec3::Z, carcass(1e6, m, b));
        assert!(w.pair_external_rows(x, z));
        for _ in 0..240 {
            let at = w.pose(body).unwrap().position;
            w.apply_force(body, push, at);
            w.step();
        }
        let (fx, fz) = (w.external_row_force(x).unwrap(), w.external_row_force(z).unwrap());
        let n = (fx / a).powi(2) + (fz / b).powi(2);
        assert!((n - 1.0).abs() < 1e-9, "caps {a}, {b}: forces {fx}, {fz} at {n} of the ellipse");
        if a == b {
            let each = -a / 2.0_f64.sqrt();
            assert!((fx - each).abs() < 1e-9 * a && (fz - each).abs() < 1e-9 * a, "{fx}, {fz} against {each}");
        }
    }
}

/// Only two distinct series rows pair: a row with itself, or with a row of another kind, is refused and counted.
#[test]
fn only_two_series_rows_pair() {
    let (mut w, body, m) = cube(DVec3::ZERO, DVec3::ZERO);
    let x = on(&mut w, body, DVec3::X, carcass(1e6, m, 100.0));
    let other = on(&mut w, body, DVec3::Z, ExternalKind::OneWay { rate: 0.0 });
    let refused = w.refused();
    assert!(!w.pair_external_rows(x, x));
    assert!(!w.pair_external_rows(x, other));
    assert_eq!(w.refused(), refused + 2);
}
