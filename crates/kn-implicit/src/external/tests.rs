//! External rows against hand calculations: friction on an ellipse, a clutch that slips and holds, a gear, a spring.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, External, Given, Grip, JointDesc, Kind, Law, Model, Settings, Side, Solver};

const STEP: f64 = 1.0 / 240.0;

fn body(mass: f64, at: DVec3, fixed: bool) -> BodyDesc {
    BodyDesc {
        mass: if fixed { 0.0 } else { mass },
        inertia: DVec3::splat(0.1 * mass),
        position: at,
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Box { half_extents: DVec3::splat(0.1) },
        friction: 0.0,
        group: 1,
        fixed,
        collides: false,
    }
}

/// A frame and `wheels` flywheels of 10 kg (1 kg·m² about their axles) on hinges along x.
fn wheels(wheels: usize) -> Model {
    let mut model = Model::default();
    model.bodies.push(body(0.0, DVec3::ZERO, true));
    for k in 0..wheels {
        model.bodies.push(body(10.0, DVec3::ZERO, false));
        model.joints.push(JointDesc {
            parent: 0,
            child: k + 1,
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
    }
    model
}

fn turns(joint: usize, ratio: f64) -> Option<Side> {
    Some(Side::Joint { joint, effort: DVec3::X * ratio })
}

fn pushes(force: DVec3) -> [Option<Side>; 3] {
    [Some(Side::Body { body: 0, force, moment: DVec3::ZERO }), None, None]
}

/// `steps` steps under `rows`, each from where the last left it.
fn go(solver: &mut Solver, rows: &[External], steps: usize) {
    let mut rows = rows.to_vec();
    for _ in 0..steps {
        solver.set_externals(&mut rows.clone());
        solver.step();
        for (i, r) in rows.iter_mut().enumerate() {
            r.was = solver.external(i);
        }
    }
}

/// Bounds of `most` newtons either way over a step.
fn within(most: f64) -> Law {
    Law { least: -most * STEP, most: most * STEP, ..Law::default() }
}

/// A 10 kg block sliding at 3, 4 m/s on an ellipse of 30 N along x by 20 N along z. The friction takes the most work it can:
/// `F · v = −√((30 · 3)² + (20 · 4)²)` = −120.4 W, so `F` = −(30² · 3, 20² · 4) / 120.4 = −(22.42, 13.29) N.
#[test]
fn a_sliding_pair_takes_the_most_work_its_ellipse_can() {
    let mut model = Model::default();
    model.bodies.push(body(10.0, DVec3::ZERO, false));
    let mut solver = Solver::new(&model, Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut state = solver.body_state(0);
    state.velocity = DVec3::new(3.0, 0.0, 4.0);
    solver.set_body_states([(0, state)]);
    let rows = [
        External { sides: pushes(DVec3::X), law: within(30.0), partner: Some(1), was: Given::default() },
        External { sides: pushes(DVec3::Z), law: within(20.0), partner: Some(0), was: Given::default() },
    ];
    solver.set_externals(&mut rows.to_vec());
    solver.step();
    let force = [0, 1].map(|i| solver.external(i).impulse / STEP);
    let v = solver.body_state(0).velocity;
    let most = (30.0 * v.x).hypot(20.0 * v.z);
    let want = [-900.0 * v.x / most, -400.0 * v.z / most];
    assert!((force[0] - want[0]).abs() < 1e-3 && (force[1] - want[1]).abs() < 1e-3, "{force:?} for {want:?}");
    assert!((force[0] + 22.42).abs() < 0.05 && (force[1] + 13.29).abs() < 0.05, "{force:?}");
    // It stops and stays: 5 m/s at 2.6 m/s² or less are gone in 2.5 s.
    go(&mut solver, &rows, 720);
    assert!(solver.body_state(0).velocity.length() < 1e-9, "{:?}", solver.body_state(0).velocity);
}

/// Two flywheels of 1 kg·m², one at 10 rad/s, on a clutch of 6 N·m: they come together at 6 rad/s² each, so in
/// 10 / 12 s, at 5 rad/s, and then turn as one.
#[test]
fn a_clutch_slips_at_its_cap_and_then_holds() {
    let mut solver = Solver::new(&wheels(2), Settings::default());
    let mut state = solver.body_state(1);
    state.spin = DVec3::X * 10.0;
    solver.set_body_states([(1, state)]);
    let row = External {
        sides: [turns(0, 1.0), turns(1, -1.0), None],
        law: within(6.0),
        partner: None,
        was: Given::default(),
    };
    go(&mut solver, &[row], 120);
    let rates = [0, 1].map(|j| solver.joint_motion(j).1);
    assert!((rates[0] - 7.0).abs() < 1e-6 && (rates[1] - 3.0).abs() < 1e-6, "half a second in: {rates:?}");
    assert!((solver.external(0).impulse / STEP + 6.0).abs() < 1e-9 && solver.external(0).bound);
    go(&mut solver, &[row], 120);
    let rates = [0, 1].map(|j| solver.joint_motion(j).1);
    assert!(rates.iter().all(|r| (r - 5.0).abs() < 1e-4), "{rates:?}");
    assert!(!solver.external(0).bound);
}

/// A differential's carrier driven by 8 N·m, one side braked by up to 4 N·m, the other free: `ω_c = (ω_1 + ω_2) / 2`
/// splits the carrier's torque into halves, so with a rigid row `2 ω_c − ω_1 − ω_2 = 0` of impulse `λ`: the held side
/// stands, and the free one turns at twice the carrier: `8 = 1 · a + 2 λ`, `λ = 1 · 2 a`, `a` = 1.6 rad/s².
#[test]
fn a_row_over_three_shafts_is_a_differential() {
    let mut solver = Solver::new(&wheels(3), Settings::default());
    solver.set_drive(0, 8.0, 0.0);
    let free = Law { least: f64::NEG_INFINITY, most: f64::INFINITY, ..Law::default() };
    let rows = [
        External {
            sides: [turns(0, 2.0), turns(1, -1.0), turns(2, -1.0)],
            law: free,
            partner: None,
            was: Given::default(),
        },
        External { sides: [turns(1, 1.0), None, None], law: within(4.0), partner: None, was: Given::default() },
    ];
    go(&mut solver, &rows, 240);
    let rates = [0, 1, 2].map(|j| solver.joint_motion(j).1);
    assert!((rates[0] - 1.6).abs() < 1e-4 && rates[1].abs() < 1e-4 && (rates[2] - 3.2).abs() < 1e-4, "{rates:?}");
}

/// A 10 kg block let down on a spring of 1 kN/m, damped, rests at `m g / k`; pushed sideways by 20 N on a grip of 0.3 of its
/// weight, 29.4 N, it stands, and at 0.1 of it slides at (20 − 9.81) / 10 m/s².
#[test]
fn a_block_rests_on_its_spring_and_its_grip_follows_its_weight() {
    let mut model = Model::default();
    model.bodies.push(body(10.0, DVec3::ZERO, false));
    let mut solver = Solver::new(&model, Settings::default());
    let (k, c) = (1_000.0, 200.0);
    let soft = 1.0 / (STEP * (STEP * k + c));
    let mut went = [0.0; 2];
    for (mu, went) in [0.3, 0.1].into_iter().zip(&mut went) {
        let mut was = [Given::default(); 2];
        for _ in 0..960 {
            let x = solver.body_state(0).at.y;
            let law = Law { soft, target: -k * x / (STEP * k + c), least: 0.0, most: f64::INFINITY, ..Law::default() };
            let grip = Law { grip: Some(Grip { normal: 0, mu, hold: 0.0 }), ..Law::default() };
            solver.set_externals(&mut vec![
                External { sides: pushes(DVec3::Y), law, partner: None, was: was[0] },
                External { sides: pushes(DVec3::X), law: grip, partner: None, was: was[1] },
            ]);
            solver.apply_force(0, DVec3::X * 20.0, solver.body_state(0).at);
            solver.step();
            was = [0, 1].map(|i| solver.external(i));
        }
        *went = solver.body_state(0).velocity.x;
    }
    let y = solver.body_state(0).at.y;
    assert!((y + 10.0 * 9.806_65 / k).abs() < 1e-6, "it rests at {y}");
    assert!(went[0].abs() < 1e-4 && (went[1] - 4.0 * (20.0 - 9.806_65) / 10.0).abs() < 1e-3, "{went:?}");
}
