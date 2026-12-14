//! The spike's own gates on small machines: a pendulum's period and energy, a light chain holding a load ten thousand
//! times heavier, a rotor at 3,600 rpm and a free body tumbling, a box held on a slope by friction for a minute, a
//! four-bar loop's closure and a rope's stretch.
#![expect(clippy::as_conversions, reason = "test arithmetic on small counts")]

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, JointDesc, Kind, Model, RopeDesc, RopeNode, RopePlace, Settings, Solver};

fn body(mass: f64, at: DVec3, fixed: bool) -> BodyDesc {
    BodyDesc {
        mass,
        inertia: DVec3::splat(mass * 1e-3),
        position: at,
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Box { half_extents: DVec3::splat(0.05) },
        friction: 0.5,
        fixed,
        collides: false,
    }
}

/// A hinge about world z through `at`.
fn hinge(m: &Model, parent: usize, child: usize, at: DVec3) -> JointDesc {
    let z = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    JointDesc {
        parent,
        child,
        kind: Kind::Hinge,
        anchor_parent: at - m.bodies[parent].position,
        frame_parent: z,
        anchor_child: at - m.bodies[child].position,
        frame_child: z,
        stiffness: 0.0,
        damping: 0.0,
        limits: None,
        start: 0.0,
    }
}

fn run(s: &mut Solver, seconds: f64) {
    let n = (seconds / s.settings.step).round() as usize;
    for _ in 0..n {
        s.step();
    }
}

#[test]
fn pendulum_keeps_its_period_and_energy() {
    let mut m = Model::default();
    let a = 0.1_f64;
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    m.bodies.push(body(1.0, DVec3::new(a.sin(), -a.cos(), 0.0), false));
    m.joints.push(hinge(&m, 0, 1, DVec3::ZERO));
    let mut s = Solver::new(&m, Settings::default());
    let e0 = s.energy();
    let mut crossings = Vec::new();
    let mut last = s.body_pose(1).0.x;
    for _ in 0..2400 {
        s.step();
        let x = s.body_pose(1).0.x;
        if last > 0.0 && x <= 0.0 {
            crossings.push(s.time());
        }
        last = x;
    }
    let period = (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
    let ideal = 2.0 * core::f64::consts::PI * (1.001_f64 / 9.806_65).sqrt();
    let lost = (e0 - s.energy()) / (e0 - (-9.806_65)).abs();
    eprintln!(
        "pendulum: period {period:.4} s (ideal {ideal:.4}), swing energy lost {:.3}%, gap {:.2e} m",
        lost * 100.0,
        s.widest_gap()
    );
    assert!((period / ideal - 1.0).abs() < 0.01);
    assert!(lost.abs() < 0.05);
    assert!(s.widest_gap() < 1e-6);
}

#[test]
fn light_chain_holds_a_load_ten_thousand_times_heavier() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    let a = 0.3_f64;
    let dir = DVec3::new(a.sin(), -a.cos(), 0.0);
    for k in 1..=6 {
        let mass = if k == 6 { 10_000.0 } else { 1.0 };
        m.bodies.push(body(mass, dir * (0.5 * k as f64), false));
        let j = hinge(&m, k - 1, k, dir * (0.5 * (k - 1) as f64));
        m.joints.push(j);
    }
    let mut s = Solver::new(&m, Settings::default());
    let mut widest = 0.0_f64;
    for _ in 0..960 {
        s.step();
        widest = widest.max(s.widest_gap());
    }
    eprintln!("chain 1:10,000: widest gap {widest:.2e} m, raised pivots {}", s.stats().raised);
    assert!(widest < 1e-4);
}

#[test]
fn rotor_at_3600_rpm_keeps_its_speed() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    let mut rotor = body(10.0, DVec3::ZERO, false);
    rotor.inertia = DVec3::new(0.5, 0.3, 0.3);
    rotor.angular_velocity = DVec3::new(377.0, 0.0, 0.0);
    m.bodies.push(rotor);
    m.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Hinge,
        anchor_parent: DVec3::ZERO,
        frame_parent: DQuat::IDENTITY,
        anchor_child: DVec3::ZERO,
        frame_child: DQuat::IDENTITY,
        stiffness: 0.0,
        damping: 0.0,
        limits: None,
        start: 0.0,
    });
    let mut s = Solver::new(&m, Settings::default());
    run(&mut s, 1.0);
    let (_, w) = s.body_velocity(1);
    eprintln!("rotor: {:.3} rad/s after 1 s, gap {:.2e} m", w.x, s.widest_gap());
    assert!((w.x / 377.0 - 1.0).abs() < 0.005);
    assert!(s.widest_gap() < 1e-6);
}

#[test]
fn tumbling_body_stays_bounded() {
    let mut m = Model::default();
    let mut b = body(1.0, DVec3::ZERO, false);
    b.inertia = DVec3::new(1.0, 2.0, 3.0);
    b.angular_velocity = DVec3::new(0.01, 10.0, 0.0);
    m.bodies.push(b);
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let mut s = Solver::new(&m, settings);
    let e0 = s.energy();
    run(&mut s, 10.0);
    eprintln!("tumbling: energy ratio {:.4}", s.energy() / e0);
    assert!(s.energy() <= e0 * (1.0 + 1e-9));
    assert!(s.energy() > e0 * 0.5);
}

#[test]
fn box_on_a_slope_holds_for_a_minute() {
    let mut m = Model::default();
    let mut ground = body(1.0, DVec3::new(0.0, -0.5, 0.0), true);
    ground.shape = Shape::Box { half_extents: DVec3::new(10.0, 0.5, 10.0) };
    ground.collides = true;
    m.bodies.push(ground);
    let mut b = body(1000.0, DVec3::new(0.0, 0.5, 0.0), false);
    b.shape = Shape::Box { half_extents: DVec3::splat(0.5) };
    b.inertia = DVec3::splat(1000.0 / 6.0);
    b.collides = true;
    m.bodies.push(b);
    let g = 9.806_65;
    let tilt = 0.2_f64;
    let settings = Settings { gravity: DVec3::new(g * tilt.sin(), -g * tilt.cos(), 0.0), ..Settings::default() };
    let mut s = Solver::new(&m, settings);
    run(&mut s, 0.5);
    let start = s.body_pose(1).0;
    run(&mut s, 60.0);
    let end = s.body_pose(1).0;
    let creep = DVec3::new(end.x - start.x, 0.0, end.z - start.z).length();
    eprintln!("slope: sank to {:.3e} m, crept {creep:.3e} m in 60 s", 0.5 - end.y);
    assert!(creep < 1e-6);
    assert!((0.5 - end.y).abs() < 1e-3);
}

#[test]
fn four_bar_loop_stays_closed() {
    // A Grashof crank-rocker (crank 0.3 m, coupler 1.03 m, rocker 0.81 m, ground 1 m): the crank turns right round.
    let (a, b, c, d) = (DVec3::ZERO, DVec3::new(0.0, 0.3, 0.0), DVec3::new(0.9, 0.8, 0.0), DVec3::new(1.0, 0.0, 0.0));
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    m.bodies.push(body(1.0, (a + b) * 0.5, false));
    m.bodies.push(body(3.0, (b + c) * 0.5, false));
    m.bodies.push(body(2.0, (c + d) * 0.5, false));
    for (p, ch, at) in [(0, 1, a), (1, 2, b), (2, 3, c), (0, 3, d)] {
        let j = hinge(&m, p, ch, at);
        m.joints.push(j);
    }
    let mut s = Solver::new(&m, Settings::default());
    s.set_drive(0, -12.0, 2.0);
    let mut widest = 0.0_f64;
    for _ in 0..1440 {
        s.step();
        widest = widest.max(s.widest_gap());
    }
    let (turned, _) = s.joint_motion(0);
    eprintln!("four-bar: crank turned {turned:.1} rad, widest gap {widest:.2e} m");
    assert!(turned.abs() > core::f64::consts::TAU);
    assert!(widest < 1e-4);
}

#[test]
fn rope_stretches_by_its_load() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    m.bodies.push(body(100.0, DVec3::new(0.0, -2.0, 0.0), false));
    m.ropes.push(RopeDesc {
        spool: None,
        nodes: vec![
            RopeNode { body: 0, place: RopePlace::Point(DVec3::ZERO) },
            RopeNode { body: 1, place: RopePlace::Point(DVec3::ZERO) },
        ],
        free: vec![2.0],
        ends: vec![(DVec3::ZERO, DVec3::new(0.0, -2.0, 0.0))],
        stiffness: 1e6,
        retardation: 0.05,
    });
    let mut s = Solver::new(&m, Settings::default());
    run(&mut s, 3.0);
    let y = s.body_pose(1).0.y;
    let stretch = -y - 2.0;
    let ideal = 100.0 * 9.806_65 * 2.0 / 1e6;
    eprintln!("rope: stretch {stretch:.4e} m (ideal {ideal:.4e}), tension {:.1} N", s.rope_tension(0, 0));
    assert!((stretch / ideal - 1.0).abs() < 0.05);
    assert!((s.rope_tension(0, 0) / 980.665 - 1.0).abs() < 0.05);
}

#[test]
fn kkt_solve_matches() {
    use crate::kkt::{Factor, Pattern};
    // A chain: bodies 0..24, rows 24..48 (row k joins bodies k-1 and k; row 24 joins body 0 only).
    let nb = 24;
    let mut dims = vec![6; nb];
    let mut edges = Vec::new();
    let mut sign = vec![1.0; nb];
    for k in 0..nb {
        dims.push(6);
        sign.push(-1.0);
        if k > 0 {
            edges.push((nb + k, k - 1));
        }
        edges.push((nb + k, k));
    }
    let p = Pattern::new(dims.clone(), &edges);
    let mut f = Factor::new(&p, sign);
    let mut seed = 1_u64;
    let mut rnd = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64) - 0.5
    };
    let n = p.unknowns;
    let mut dense = vec![vec![0.0; n]; n];
    for g in 0..dims.len() {
        let o = p.offset[g];
        for r in 0..6 {
            let v = if g < nb { 1.0 + 1000.0 * (g as f64) } else { -1e-6 };
            f.a[p.diag[g]][r * 6 + r] = v;
            dense[o + r][o + r] = v;
        }
    }
    for (e, &(rg, b)) in edges.iter().enumerate() {
        let (slot, tr) = p.edge[e];
        for r in 0..6 {
            for c in 0..6 {
                let v = rnd();
                if tr {
                    f.a[slot][c * 6 + r] = v;
                } else {
                    f.a[slot][r * 6 + c] = v;
                }
                dense[p.offset[rg] + r][p.offset[b] + c] = v;
                dense[p.offset[b] + c][p.offset[rg] + r] = v;
            }
        }
    }
    let rhs: Vec<f64> = (0..n).map(|_| rnd()).collect();
    let mut x = rhs.clone();
    f.factor(&p, true);
    f.solve(&p, &mut x);
    let res: f64 = (0..n).map(|i| ((0..n).map(|j| dense[i][j] * x[j]).sum::<f64>() - rhs[i]).abs()).fold(0.0, f64::max);
    let size: f64 = x.iter().map(|v| v.abs()).fold(0.0, f64::max);
    eprintln!("kkt residual {res:.3e} (x up to {size:.3e}) order {:?}", p.order);
    assert!(res < 1e-6 * size.max(1.0));
    // Passes that change a body's block and a row group's: redoing only their columns' paths to the root gives a
    // full factorisation's answer bit for bit, pass after pass, and redoes fewer than every column.
    let mut changes = [(2, 7, 0.25), (nb + 3, 0, -1e-6), (0, 0, 5.0)].into_iter();
    for _ in 0..2 {
        for (g, at, by) in changes.by_ref().take(2) {
            f.touch(p.diag[g]);
            f.a[p.diag[g]][at] += by;
        }
        let redone = f.refactor(&p);
        let mut part = rhs.clone();
        f.solve(&p, &mut part);
        let mut whole = f.clone();
        whole.factor(&p, false);
        let mut full = rhs.clone();
        whole.solve(&p, &mut full);
        eprintln!("partial redid {redone:?} of {} columns", p.order.len());
        assert!(redone.is_some_and(|r| r < p.order.len()));
        assert_eq!(part, full);
    }
    // Split across three threads' shares, slots renumbered: the same factorisation bit for bit.
    let mut q = p.clone();
    q.split(3);
    assert!(!q.shares.is_empty());
    let mut g3 = Factor::new(&q, f.sign.clone());
    for g in 0..dims.len() {
        g3.a[q.diag[g]] = f.a[p.diag[g]];
    }
    for e in 0..edges.len() {
        g3.a[q.edge[e].0] = f.a[p.edge[e].0];
    }
    f.factor(&p, true);
    g3.factor(&q, true);
    let (mut one, mut three) = (rhs.clone(), rhs.clone());
    f.solve(&p, &mut one);
    g3.solve(&q, &mut three);
    assert_eq!(one, three);
}

/// A drum's spool leaves at its first layer's radius until that layer is full, then a layer's step higher (as
/// `kn-rope`'s: a 0.8 m drum of 0.37 m root holds 20 turns of a 40 mm rope a layer, 46.5 m).
#[test]
fn spool_steps_up_a_layer() {
    let mut s = crate::Spool { root: 0.37, width: 0.8, diameter: 0.04, length: 40.0 };
    assert!((s.radius() - 0.37).abs() < 1e-15);
    s.length = 50.0;
    assert!((s.radius() - (0.37 + 0.04 * kn_math::det::sqrt(3.0) / 2.0)).abs() < 1e-15);
}
