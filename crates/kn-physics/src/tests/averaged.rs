//! Compliant rows whose force is its mean over each substep (`World::average_external_row`, `kn-constraint`'s
//! `external.rs`, issue #129): a spring takes no energy from what it moves, on a free body and across two joints, nor
//! gives any as it comes free, and its damper damps as it should.

use kn_math::DVec3;

use crate::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointId, JointKind, JointMotion, Material, Pose, RowSide, Settings,
    Shape, World,
};

/// A 0.2 m steel cube (62.8 kg) at the origin moving along x at `speed` under `gravity` along x, on a row of `kind`
/// along x at its mean force: the world, the cube, its mass and the row.
fn cube(speed: f64, gravity: f64, kind: ExternalKind) -> (World, BodyId, f64, ExternalRowId) {
    let mut w = World::new(Settings { gravity: DVec3::X * gravity, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let mass = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::default());
    desc.velocity = DVec3::X * speed;
    let body = w.add_body(&desc).unwrap();
    let side = RowSide::Body { body, force: DVec3::X, point: DVec3::ZERO, moment: DVec3::ZERO };
    let row = w.add_external_row(&[side], kind).unwrap();
    assert!(w.average_external_row(row, true));
    (w, body, mass, row)
}

fn spring(stiffness: f64, damping: f64, position: f64, [least, most]: [f64; 2]) -> ExternalKind {
    ExternalKind::Compliant { stiffness, damping, position, least, most }
}

fn state(w: &World, body: BodyId) -> (f64, f64) {
    (w.pose(body).unwrap().position.x, w.velocity(body).unwrap().0.x)
}

/// The cube at 1 m/s on a spring of 8 Hz (its turn 0.21 rad a step) keeps `½ m v² + ½ k x²` for a minute, to 1e-9 of
/// it, and its force now is `−k x`; with the force read at the step's end, the default, a sixth of a second takes a
/// quarter of it.
#[test]
fn a_spring_at_its_mean_force_keeps_its_energy() {
    let hertz = 2.0 * core::f64::consts::PI * 8.0;
    let free = [f64::NEG_INFINITY, f64::INFINITY];
    let (_, _, m, _) = cube(1.0, 0.0, spring(1.0, 0.0, 0.0, free));
    let k = m * hertz * hertz;
    let (mut w, body, _, row) = cube(1.0, 0.0, spring(k, 0.0, 0.0, free));
    let energy = |w: &World| {
        let (x, v) = state(w, body);
        0.5 * (m * v * v + k * x * x)
    };
    let start = energy(&w);
    let mut furthest = 0.0_f64;
    for n in 0..240 * 60 {
        w.step();
        assert!((energy(&w) - start).abs() < 1e-9 * start, "step {n}: {} J of {start}", energy(&w));
        let x = state(&w, body).0;
        assert!((w.compliant_row_force_now(row).unwrap() + k * x).abs() < 1e-6 * k * 0.02);
        furthest = furthest.max(x);
    }
    assert!((furthest - 1.0 / hertz).abs() < 0.01 / hertz, "out to {furthest} m");
    let (mut w, _, _, row) = cube(1.0, 0.0, spring(k, 0.0, 0.0, free));
    assert!(w.average_external_row(row, false));
    for _ in 0..40 {
        w.step();
    }
    assert!(energy(&w) < 0.75 * start, "read at the end it keeps {} J of {start}", energy(&w));
}

/// Two rotors joined by a torsion spring across their hinges (`rotors` of `tests/external.rs`), one turning at 1 rad/s:
/// their turning and the spring's energy together stay to 1e-9 for ten seconds, as does their momentum.
#[test]
fn a_spring_across_two_joints_keeps_its_energy() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let i = crate::MassProperties::of(&shape, &Material::STEEL).inertia[0].value();
    let joints: [JointId; 2] = [(0.0, 1.0), (2.0, 0.0)].map(|(z, spin)| {
        let at = DVec3::new(0.0, 2.0, z);
        let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at - DVec3::X * 0.4));
        let post = w.add_body(&post).unwrap();
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
        desc.angular_velocity = DVec3::X * spin;
        let body = w.add_body(&desc).unwrap();
        let d = super::joint_here(&w, JointKind::Hinge { limits: None }, post, body, at, DVec3::X);
        w.add_joint(post, body, &d).unwrap()
    });
    let k = i * 900.0;
    let [a, b] = joints;
    let sides = [RowSide::Joint { joint: a, j: DVec3::X }, RowSide::Joint { joint: b, j: -DVec3::X }];
    let row = w.add_external_row(&sides, spring(k, 0.0, 0.0, [f64::NEG_INFINITY, f64::INFINITY])).unwrap();
    assert!(w.average_external_row(row, true));
    let rates = |w: &World| {
        joints.map(|j| match w.joint_motion(j) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => panic!("not a hinge"),
        })
    };
    for n in 0..2400 {
        w.step();
        let ([p, q], x) = (rates(&w), w.external_row_position(row).unwrap());
        let energy = 0.5 * (i * (p * p + q * q) + k * x * x);
        assert!((energy - 0.5 * i).abs() < 1e-9 * i, "step {n}: {energy} J of {}", 0.5 * i);
        assert!((p + q - 1.0).abs() < 1e-9, "step {n}: {p} + {q} rad/s");
    }
}

/// The cube at 1 m/s strikes a spring that only pushes, 30 mm off, wherever in a step it meets and leaves it, and comes
/// back at the speed it struck with, within 0.05 % (the solve takes the
/// spring as straight about where it last stood, so the step it comes free in is a little off).
#[test]
fn a_spring_that_only_pushes_returns_what_it_took() {
    for (hertz, gap) in [(8.0, 0.030), (8.0, 0.031), (20.0, 0.0322), (3.0, 0.0333)] {
        let (_, _, m, _) = cube(1.0, 0.0, spring(1.0, 0.0, 0.0, [f64::NEG_INFINITY, 0.0]));
        let omega = 2.0 * core::f64::consts::PI * hertz;
        let kind = spring(m * omega * omega, 0.0, -gap, [f64::NEG_INFINITY, 0.0]);
        let (mut w, body, _, _) = cube(1.0, 0.0, kind);
        for _ in 0..120 {
            w.step();
        }
        let (x, v) = state(&w, body);
        assert!(x < gap, "still on the spring at {x} m");
        assert!((v + 1.0).abs() < 5e-4, "{hertz} Hz, {gap} m off: back at {v} m/s");
    }
}

/// With a damper of 5 % of critical, the cube dropped onto the spring swings about `m g / k` and settles there still,
/// each swing `exp(−ζ ω t)` of the first within 1 %.
#[test]
fn a_damped_spring_at_its_mean_force_settles_at_its_load() {
    let omega = 2.0 * core::f64::consts::PI * 4.0;
    let zeta = 0.05;
    let free = [f64::NEG_INFINITY, f64::INFINITY];
    let (_, _, m, _) = cube(0.0, 0.0, spring(1.0, 0.0, 0.0, free));
    let (mut w, body, _, row) = cube(0.0, 9.806_65, spring(m * omega * omega, 2.0 * zeta * m * omega, 0.0, free));
    let rest = 9.806_65 / (omega * omega);
    // The swing's envelope, from its place and its speed (Rao, *Mechanical Vibrations*, §2.6).
    let damped = omega * (1.0 - zeta * zeta).sqrt();
    let reach = |w: &World| {
        let (x, v) = state(w, body);
        let y = (v + zeta * omega * (x - rest)) / damped;
        (x - rest).hypot(y)
    };
    let start = reach(&w);
    for n in 1..=240 {
        w.step();
        let want = start * (-zeta * omega * f64::from(n) / 240.0).exp();
        assert!((reach(&w) - want).abs() < 0.01 * start, "step {n}: swinging {} m against {want}", reach(&w));
    }
    for _ in 0..240 * 20 {
        w.wake(body);
        w.step();
    }
    let (x, v) = state(&w, body);
    assert!((x - rest).abs() < 1e-9 && v.abs() < 1e-9, "at {x} m against {rest}, moving at {v} m/s");
    assert!((w.external_row_force(row).unwrap() + m * 9.806_65).abs() < 1e-6 * m);
}
