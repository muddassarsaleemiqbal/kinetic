//! The spike's own gates on small machines: a pendulum's period and energy, a light chain holding a load ten thousand
//! times heavier, a rotor at 3,600 rpm and a free body tumbling, a box held on a slope by friction for a minute, a
//! four-bar loop's closure and a rope's stretch.
#![expect(clippy::as_conversions, reason = "test arithmetic on small counts")]

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, JointDesc, Kind, Model, RopeDesc, RopeNode, RopePlace, Settings, Solver};

pub(crate) fn body(mass: f64, at: DVec3, fixed: bool) -> BodyDesc {
    BodyDesc {
        mass,
        inertia: DVec3::splat(mass * 1e-3),
        position: at,
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Box { half_extents: DVec3::splat(0.05) },
        friction: 0.5,
        group: 0,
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
        friction: 0.0,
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
        friction: 0.0,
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
            RopeNode { body: 0, place: RopePlace::Point(DVec3::ZERO), off: false },
            RopeNode { body: 1, place: RopePlace::Point(DVec3::ZERO), off: false },
        ],
        free: vec![2.0],
        ends: vec![(DVec3::ZERO, DVec3::new(0.0, -2.0, 0.0))],
        stiffness: 1e6,
        retardation: 0.05,
        mass: 0.0,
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
    f.solve_kept(&p, &mut x);
    let res: f64 = (0..n).map(|i| ((0..n).map(|j| dense[i][j] * x[j]).sum::<f64>() - rhs[i]).abs()).fold(0.0, f64::max);
    let size: f64 = x.iter().map(|v| v.abs()).fold(0.0, f64::max);
    eprintln!("kkt residual {res:.3e} (x up to {size:.3e}) order {:?}", p.order);
    assert!(res < 1e-6 * size.max(1.0));
    // Passes that change a body's block and a row group's: redoing only their columns' paths to the root gives a
    // full factorisation's answer bit for bit, pass after pass, and redoes fewer than every column; and the kept
    // solve, which makes again only the forward values on the changed paths and below a changed right side (§77),
    // gives the whole solve's bit for bit.
    let mut changes = [(2, 7, 0.25), (nb + 3, 0, -1e-6), (0, 0, 5.0)].into_iter();
    let mut moved = rhs.clone();
    for pass in 0..2 {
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
        if pass == 1 {
            // A pass that changes no block, only a right side: only that row's path is made again.
            assert_eq!(f.refactor(&p), Some(0));
            moved[p.offset[p.order[0]] + 2] += 0.5;
        }
        let mut kept = moved.clone();
        f.solve_kept(&p, &mut kept);
        let mut again = moved.clone();
        whole.solve(&p, &mut again);
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&kept), bits(&again), "pass {pass}: the kept solve differs from the whole one");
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

/// Coulomb dry friction on a slider: under 90 % of breakaway force it holds still with zero creep; under 2× breakaway
/// force it accelerates at `(F - F_f) / m`, and when the drive stops it decelerates at `F_f / m` to a dead stop.
#[test]
fn slider_dry_friction_holds_under_breakaway_and_slides_past_it() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    m.bodies.push(body(10.0, DVec3::ZERO, false));
    m.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Slider,
        anchor_parent: DVec3::ZERO,
        frame_parent: DQuat::IDENTITY,
        anchor_child: DVec3::ZERO,
        frame_child: DQuat::IDENTITY,
        stiffness: 0.0,
        damping: 0.0,
        friction: 100.0,
        limits: None,
        start: 0.0,
    });
    let mut s = Solver::new(&m, Settings { gravity: DVec3::ZERO, ..Settings::default() });
    // 90 N < 100 N breakaway: holds completely still over 1 s.
    s.set_drive(0, 90.0, 0.0);
    run(&mut s, 1.0);
    let (q_hold, qd_hold) = s.joint_motion(0);
    assert!(q_hold.abs() < 1e-4 && qd_hold.abs() < 1e-4, "crept under 90 N: q={q_hold}, qd={qd_hold}");

    // 200 N > 100 N breakaway for 0.5 s: net a = (200 - 100) / 10 = 10 m/s², v ≈ 5.0 m/s.
    s.set_drive(0, 200.0, 0.0);
    run(&mut s, 0.5);
    let (_, qd_slide) = s.joint_motion(0);
    assert!((qd_slide - 5.0).abs() < 0.05, "expected ~5.0 m/s, got {qd_slide}");

    // Remove drive: friction decelerates at -10 m/s², stops in 0.5 s and stays stopped.
    s.set_drive(0, 0.0, 0.0);
    run(&mut s, 0.75);
    let (q_stop, qd_stop) = s.joint_motion(0);
    assert!(qd_stop.abs() < 1e-4, "did not stop: qd={qd_stop}");
    run(&mut s, 0.5);
    let (q_later, _) = s.joint_motion(0);
    assert!((q_later - q_stop).abs() < 1e-5, "crept after stop: {q_stop} -> {q_later}");
}

/// A stiffly damped slider with seal friction and no load, started at 1 mm/s, stops in its first step and stays put.
/// Backward Euler on the damper (Hairer & Wanner, *Solving ODEs II*, IV.3) with Coulomb friction `F_f` opposing the
/// motion gives `v⁺ = max(0, m v − h F_f) / (m + h c)`: `m v` = 0.01 N s against `h F_f` = 0.42 N s, so `v⁺` = 0 in the
/// first step, and then nothing moves it. The joint's compliance (`1e-11` m/N, SPOOK's `4 ε / (h² (1 + 4 d))` on the
/// 0.01 N s it takes to stop) leaves it 2.6e-9 m/s in that step. Each step's active set settles in at most two passes
/// (slide, then stick).
#[test]
fn damped_slider_with_friction_stops_dead() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    let mut ram = body(10.0, DVec3::ZERO, false);
    ram.velocity = DVec3::new(1e-3, 0.0, 0.0);
    m.bodies.push(ram);
    m.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Slider,
        anchor_parent: DVec3::ZERO,
        frame_parent: DQuat::IDENTITY,
        anchor_child: DVec3::ZERO,
        frame_child: DQuat::IDENTITY,
        stiffness: 0.0,
        damping: 1e6,
        friction: 100.0,
        limits: None,
        start: 0.0,
    });
    let mut s = Solver::new(&m, Settings { gravity: DVec3::ZERO, ..Settings::default() });
    s.step();
    let (q_stop, qd_stop) = s.joint_motion(0);
    assert!(qd_stop.abs() < 1e-8 && q_stop.abs() < 1e-9, "still moving after a step: q={q_stop}, qd={qd_stop}");
    run(&mut s, 1.0);
    let (q_later, qd_later) = s.joint_motion(0);
    assert!(q_later.abs() < 1e-9 && qd_later.abs() < 1e-8, "crept: q={q_later}, qd={qd_later}");
    let st = s.stats();
    assert!(st.factorisations <= 2 * st.steps, "{} passes in {} steps", st.factorisations, st.steps);
}

/// Coulomb dry friction on a hinge: holds under 90 % of breakaway torque and accelerates at `(τ - τ_f) / I` past it.
#[test]
fn hinge_dry_friction_holds_under_breakaway_and_turns_past_it() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    let mut wheel = body(10.0, DVec3::ZERO, false);
    wheel.inertia = DVec3::new(2.0, 2.0, 2.0);
    m.bodies.push(wheel);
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
        friction: 20.0,
        limits: None,
        start: 0.0,
    });
    let mut s = Solver::new(&m, Settings { gravity: DVec3::ZERO, ..Settings::default() });
    s.set_drive(0, 18.0, 0.0);
    run(&mut s, 1.0);
    let (q, qd) = s.joint_motion(0);
    assert!(q.abs() < 1e-4 && qd.abs() < 1e-4, "crept under 18 N m: q={q}, qd={qd}");

    // 40 N m > 20 N m for 0.5 s: alpha = (40 - 20) / 2 = 10 rad/s², omega ≈ 5.0 rad/s.
    s.set_drive(0, 40.0, 0.0);
    run(&mut s, 0.5);
    let (_, omega) = s.joint_motion(0);
    assert!((omega - 5.0).abs() < 0.05, "expected ~5.0 rad/s, got {omega}");
}

/// Euler-Eytelwein capstan friction over a fixed bar (wrap π, μ = 0.2, ratio e^{0.2π} ≈ 1.874): a 1.5:1 load ratio
/// holds still, while a 2.5:1 load ratio slips towards the heavy side.
#[test]
fn rope_capstan_holds_within_ratio_and_slips_past_it() {
    let run_ratio = |heavy: f64| {
        let mut m = Model::default();
        m.bodies.push(body(1.0, DVec3::ZERO, true)); // fixed bar at origin
        m.bodies.push(body(10.0, DVec3::new(-0.2, -2.0, 0.0), false)); // left weight
        m.bodies.push(body(heavy, DVec3::new(0.2, -2.0, 0.0), false)); // right weight
        m.ropes.push(RopeDesc {
            spool: None,
            nodes: vec![
                RopeNode { body: 1, place: RopePlace::Point(DVec3::ZERO), off: false },
                RopeNode {
                    body: 0,
                    place: RopePlace::Rim {
                        centre: DVec3::ZERO,
                        axis: DVec3::Z,
                        radius: 0.2,
                        slip_friction: Some(0.2),
                        sense: -1.0,
                    },
                    off: false,
                },
                RopeNode { body: 2, place: RopePlace::Point(DVec3::ZERO), off: false },
            ],
            free: vec![2.0, 2.0],
            ends: vec![
                (DVec3::new(-0.2, -2.0, 0.0), DVec3::new(-0.2, 0.0, 0.0)),
                (DVec3::new(0.2, 0.0, 0.0), DVec3::new(0.2, -2.0, 0.0)),
            ],
            stiffness: 1e6,
            retardation: 0.02,
            mass: 0.0,
        });
        let mut s = Solver::new(&m, Settings::default());
        run(&mut s, 0.5);
        s.body_pose(2).0.y
    };
    // 15 kg vs 10 kg (1.5 < 1.874): holds within rope stretch (< 5 mm).
    let y_hold = run_ratio(15.0);
    assert!((y_hold - (-2.0)).abs() < 0.01, "slipped below capstan ratio: y={y_hold}");
    // 25 kg vs 10 kg (2.5 > 1.874): analytic a = (25 - 10*R)/(25 + 10*R) * g ≈ 1.402 m/s², drop ≈ 0.1753 m in 0.5 s.
    let y_slip = run_ratio(25.0);
    let r = kn_math::det::exp(0.2 * core::f64::consts::PI);
    let a = (25.0 - 10.0 * r) / (25.0 + 10.0 * r) * 9.806_65;
    let ideal = -2.0 - 0.5 * a * 0.25;
    assert!((y_slip - ideal).abs() < 0.015, "capstan slip mismatch: got {y_slip:.4}, ideal {ideal:.4}");
}

/// A drum that runs out of spooled rope clamps payout at zero and holds its hanging load.
#[test]
fn empty_drum_clamps_payout_and_holds_hook() {
    let mut m = Model::default();
    m.bodies.push(body(1.0, DVec3::ZERO, true));
    let mut drum = body(50.0, DVec3::ZERO, false);
    drum.inertia = DVec3::splat(5.0);
    drum.angular_velocity = DVec3::new(0.0, 0.0, 4.0); // paying out
    m.bodies.push(drum);
    m.bodies.push(body(100.0, DVec3::new(0.2, -2.0, 0.0), false));
    m.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Hinge,
        anchor_parent: DVec3::ZERO,
        frame_parent: DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2),
        anchor_child: DVec3::ZERO,
        frame_child: DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2),
        stiffness: 0.0,
        damping: 0.0,
        friction: 0.0,
        limits: None,
        start: 0.0,
    });
    m.ropes.push(RopeDesc {
        spool: Some(crate::Spool { root: 0.2, width: 0.4, diameter: 0.02, length: 0.15 }),
        nodes: vec![
            RopeNode {
                body: 1,
                place: RopePlace::Rim {
                    centre: DVec3::ZERO,
                    axis: DVec3::Z,
                    radius: 0.2,
                    slip_friction: None,
                    sense: -1.0,
                },
                off: false,
            },
            RopeNode { body: 2, place: RopePlace::Point(DVec3::ZERO), off: false },
        ],
        free: vec![2.0],
        ends: vec![(DVec3::new(0.2, 0.0, 0.0), DVec3::new(0.2, -2.0, 0.0))],
        stiffness: 1e7,
        retardation: 0.02,
        mass: 0.0,
    });
    let mut s = Solver::new(&m, Settings::default());
    // Drive drum to keep paying out past the 0.15 m on the spool.
    s.set_drive(0, 50.0, 0.0);
    run(&mut s, 1.0);
    let y = s.body_pose(2).0.y;
    // Started at -2.0 m with 0.15 m on spool -> must stop near -2.15 m, never run away!
    assert!(y > -2.25 && y < -2.05, "empty drum failed to clamp payout: hook y={y}");
}

/// Three stacked 0.4 m dynamic boxes settle solidly on the ground and hold their heights.
#[test]
fn dynamic_box_stack_holds_steady() {
    let mut m = Model::default();
    let mut g = body(0.0, DVec3::new(0.0, -0.5, 0.0), true);
    g.shape = Shape::Box { half_extents: DVec3::new(10.0, 0.5, 10.0) };
    g.collides = true;
    m.bodies.push(g);
    for k in 0..3_usize {
        let mut b = body(10.0, DVec3::new(0.0, 0.205 + 0.405 * k as f64, 0.0), false);
        b.shape = Shape::Box { half_extents: DVec3::splat(0.2) };
        b.inertia = DVec3::splat(10.0 * 0.16 / 6.0);
        b.collides = true;
        m.bodies.push(b);
    }
    let mut s = Solver::new(&m, Settings::default());
    run(&mut s, 2.0);
    for k in 0..3_usize {
        let y = s.body_pose(1 + k).0.y;
        let ideal = 0.2 + 0.4 * k as f64;
        assert!((y - ideal).abs() < 0.015, "box {k} height {y:.4} vs ideal {ideal:.4}");
    }
}

/// Head-on collision between two dynamic boxes in zero gravity conserves total linear momentum.
#[test]
fn head_on_collision_conserves_momentum() {
    let mut m = Model::default();
    let mut a = body(5.0, DVec3::new(-0.5, 0.0, 0.0), false);
    a.shape = Shape::Box { half_extents: DVec3::splat(0.2) };
    a.inertia = DVec3::splat(5.0 * 0.16 / 6.0);
    a.velocity = DVec3::new(2.0, 0.0, 0.0);
    a.collides = true;
    let mut b = body(10.0, DVec3::new(0.5, 0.0, 0.0), false);
    b.shape = Shape::Box { half_extents: DVec3::splat(0.2) };
    b.inertia = DVec3::splat(10.0 * 0.16 / 6.0);
    b.velocity = DVec3::new(-1.0, 0.0, 0.0);
    b.collides = true;
    m.bodies.push(a);
    m.bodies.push(b);
    let p0 = 5.0 * 2.0 - 10.0; // 0.0 kg m/s
    let mut s = Solver::new(&m, Settings { gravity: DVec3::ZERO, sleep: false, ..Settings::default() });
    run(&mut s, 0.5);
    let va = s.body_velocity(0).0;
    let vb = s.body_velocity(1).0;
    let p1 = 5.0 * va.x + 10.0 * vb.x;
    assert!((p1 - p0).abs() < 1e-3, "momentum drift: {p0} -> {p1} (va={va}, vb={vb})");
    assert!(s.body_pose(1).0.x - s.body_pose(0).0.x >= 0.39, "boxes passed through each other");
}

/// A resting loose box falls asleep after 0.5 s and wakes when struck by another box.
#[test]
fn resting_loose_box_sleeps_and_wakes_on_impact() {
    let mut m = Model::default();
    let mut g = body(0.0, DVec3::new(0.0, -0.5, 0.0), true);
    g.shape = Shape::Box { half_extents: DVec3::new(20.0, 0.5, 20.0) };
    g.collides = true;
    m.bodies.push(g);
    let mut target = body(5.0, DVec3::new(0.0, 0.2, 0.0), false);
    target.shape = Shape::Box { half_extents: DVec3::splat(0.2) };
    target.inertia = DVec3::splat(5.0 * 0.16 / 6.0);
    target.collides = true;
    m.bodies.push(target);
    let mut striker = body(5.0, DVec3::new(-3.0, 0.2, 0.0), false);
    striker.shape = Shape::Box { half_extents: DVec3::splat(0.2) };
    striker.inertia = DVec3::splat(5.0 * 0.16 / 6.0);
    striker.velocity = DVec3::new(4.0, 0.0, 0.0);
    striker.friction = 0.0;
    striker.collides = true;
    m.bodies.push(striker);
    let mut s = Solver::new(&m, Settings::default());
    // At 0.6 s striker is at -0.6 m (not hit yet), target has slept.
    run(&mut s, 0.6);
    assert!(s.is_asleep(1), "resting target should be asleep before impact");
    // By 1.0 s striker has hit target and woken it.
    run(&mut s, 0.4);
    assert!(!s.is_asleep(1), "target should wake on impact");
    assert!(s.body_pose(1).0.x > 0.1, "target should have moved after impact: x={}", s.body_pose(1).0.x);
}

/// P5 dynamic cargo merging in `kn-implicit`: a loose crate resting on a sliding articulated bed merges into the bed's
/// composite spatial inertia, rides with it under gentle acceleration, and splits to slide once pushed past `μ g`.
#[test]
fn merged_cargo_rides_on_bed_and_splits_past_mu_g() {
    let mut m = Model::default();
    let g = body(0.0, DVec3::ZERO, true);
    m.bodies.push(g);
    let mut bed = body(100.0, DVec3::new(0.0, 1.0, 0.0), false);
    bed.shape = Shape::Box { half_extents: DVec3::new(1.0, 0.05, 0.5) };
    bed.inertia = DVec3::splat(10.0);
    bed.friction = 0.4;
    bed.collides = true;
    m.bodies.push(bed);
    m.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Slider,
        anchor_parent: DVec3::new(0.0, 1.0, 0.0),
        frame_parent: DQuat::IDENTITY,
        anchor_child: DVec3::ZERO,
        frame_child: DQuat::IDENTITY,
        stiffness: 0.0,
        damping: 0.0,
        friction: 0.0,
        limits: None,
        start: 0.0,
    });
    let mut crate_b = body(10.0, DVec3::new(0.0, 1.202, 0.0), false);
    crate_b.shape = Shape::Box { half_extents: DVec3::splat(0.15) };
    crate_b.inertia = DVec3::splat(10.0 * 0.09 / 6.0);
    crate_b.friction = 0.4;
    crate_b.collides = true;
    m.bodies.push(crate_b);
    let mut s = Solver::new(&m, Settings::default());
    // Let crate settle and merge onto bed (0.6 s).
    run(&mut s, 0.6);
    assert_eq!(s.cargo_counts().0, 1, "crate should have merged onto bed");
    // Gentle drive: a = 2.0 m/s² < μg (3.92 m/s²) -> stays merged and rides with bed!
    s.set_drive(0, 220.0, 0.0);
    run(&mut s, 0.4);
    assert_eq!(s.cargo_counts().0, 1, "crate should remain merged below μg");
    // Hard drive: a ≈ 8 m/s² > 1.5 μg -> splits immediately and slides back relative to bed!
    s.set_drive(0, 900.0, 0.0);
    run(&mut s, 0.2);
    let (merged, merges, splits) = s.cargo_counts();
    assert_eq!((merged, merges, splits), (0, 1, 1), "crate should have split past μg");
    assert!(s.body_pose(2).0.x < s.body_pose(1).0.x - 0.02, "crate should slide back after split");
}

/// P5: a stack of crates on a bed merges as soon as every crate has rested on the bed for `SETTLE_TIME`, all in one
/// scan, bottom-up: a crate's stillness is timed against the bed through the crates under it, not from when the
/// crate under it merged (which merged a three-high stack a quarter second a layer).
#[test]
fn a_resting_stack_merges_together() {
    let mut m = Model::default();
    m.bodies.push(body(0.0, DVec3::ZERO, true));
    let mut bed = body(100.0, DVec3::new(0.0, 1.0, 0.0), false);
    bed.shape = Shape::Box { half_extents: DVec3::new(1.0, 0.05, 0.5) };
    bed.inertia = DVec3::splat(10.0);
    bed.friction = 0.4;
    bed.collides = true;
    m.bodies.push(bed);
    m.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Slider,
        anchor_parent: DVec3::new(0.0, 1.0, 0.0),
        frame_parent: DQuat::IDENTITY,
        anchor_child: DVec3::ZERO,
        frame_child: DQuat::IDENTITY,
        stiffness: 0.0,
        damping: 0.0,
        friction: 0.0,
        limits: None,
        start: 0.0,
    });
    for level in [0.0, 1.0, 2.0] {
        let mut c = body(10.0, DVec3::new(0.0, 1.201 + 0.301 * level, 0.0), false);
        c.shape = Shape::Box { half_extents: DVec3::splat(0.15) };
        c.inertia = DVec3::splat(10.0 * 0.09 / 6.0);
        c.friction = 0.4;
        c.collides = true;
        m.bodies.push(c);
    }
    let mut s = Solver::new(&m, Settings::default());
    // Resting within a few steps, each crate is still for 0.25 s by about 0.3 s; scans come every 8 steps (1/30 s).
    run(&mut s, 0.4);
    assert_eq!(s.cargo_counts().0, 3, "the whole stack should have merged by 0.4 s");
    let top = s.body_pose(4).0.y;
    run(&mut s, 0.5);
    assert!((s.body_pose(4).0.y - top).abs() < 1e-4, "the merged stack should hold still on its bed");
}

/// P4.4 dynamic mass update, external force, runtime body addition, and reaction-load recovery.
#[test]
fn dynamic_mass_external_force_add_body_and_reactions() {
    let mut m = Model::default();
    let mut g = body(0.0, DVec3::new(0.0, -0.5, 0.0), true);
    g.shape = Shape::Box { half_extents: DVec3::new(20.0, 0.5, 20.0) };
    g.collides = true;
    m.bodies.push(g);
    let mut bob = body(10.0, DVec3::new(1.0, 2.0, 0.0), false);
    bob.inertia = DVec3::splat(1.0);
    m.bodies.push(bob);
    m.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Hinge,
        anchor_parent: DVec3::new(0.0, 2.0, 0.0),
        frame_parent: DQuat::IDENTITY,
        anchor_child: DVec3::new(-1.0, 0.0, 0.0),
        frame_child: DQuat::IDENTITY,
        stiffness: 0.0,
        damping: 0.0,
        friction: 0.0,
        limits: Some([0.0, 0.0]),
        start: 0.0,
    });
    let mut s = Solver::new(&m, Settings { sleep: false, ..Settings::default() });
    s.set_track_reactions(true);
    run(&mut s, 0.2);
    let idx = s.reaction_index();
    let mut loads = Vec::new();
    s.indexed_loads(&idx, 1, &mut loads);
    let fy: f64 = loads.iter().map(|l| l.force.y).sum();
    let expected = 10.0 * s.gravity().length();
    assert!((fy - expected).abs() < 1.0, "hinge reaction {fy:.2} vs expected {expected:.2}");
    // Halve mass dynamically and verify reaction halves too.
    s.set_mass(1, 5.0, DVec3::splat(0.5));
    run(&mut s, 0.2);
    let idx = s.reaction_index();
    s.indexed_loads(&idx, 1, &mut loads);
    let fy2: f64 = loads.iter().map(|l| l.force.y).sum();
    assert!((fy2 - 0.5 * expected).abs() < 1.0, "post-set_mass reaction {fy2:.2} vs {}", 0.5 * expected);
    // Add a detached loose box at runtime, apply an external horizontal force, and let it settle on ground.
    let mut piece = body(4.0, DVec3::new(3.0, 0.25, 0.0), false);
    piece.shape = Shape::Box { half_extents: DVec3::splat(0.2) };
    piece.inertia = DVec3::splat(4.0 * 0.16 / 6.0);
    piece.friction = 0.0;
    piece.collides = true;
    let pid = s.add_body(&piece);
    for _ in 0..24 {
        let pos = s.body_pose(pid).0;
        s.apply_force(pid, DVec3::new(20.0, 0.0, 0.0), pos);
        s.step();
    }
    assert!(s.body_velocity(pid).0.x > 0.45, "external force should accelerate piece: vx={}", s.body_velocity(pid).0.x);
    run(&mut s, 0.3);
    let idx = s.reaction_index();
    s.indexed_loads(&idx, pid, &mut loads);
    let gy: f64 = loads.iter().map(|l| l.force.y).sum();
    let piece_weight = 4.0 * s.gravity().length();
    assert!((gy - piece_weight).abs() < 1.0, "ground reaction {gy:.2} vs {piece_weight:.2}");
}
