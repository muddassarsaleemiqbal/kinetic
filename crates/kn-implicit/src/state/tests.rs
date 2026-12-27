use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, JointDesc, Kind, Model, ReactionLoad, Settings, Solver};

/// A cart: a 200 kg bed hinged on two 20 kg, 0.3 m wheels, standing on a floor.
fn cart() -> Model {
    let mut model = Model::default();
    let body = |mass: f64, position: DVec3, shape: Shape, fixed: bool| BodyDesc {
        mass,
        inertia: DVec3::splat(mass * 0.05),
        position,
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape,
        friction: 0.6,
        group: u32::from(!fixed),
        fixed,
        collides: true,
    };
    let half = DVec3::new(50.0, 0.5, 50.0);
    model.bodies.push(body(0.0, DVec3::new(0.0, -0.5, 0.0), Shape::Box { half_extents: half }, true));
    let bed = Shape::Box { half_extents: DVec3::new(1.0, 0.05, 0.4) };
    model.bodies.push(body(200.0, DVec3::new(0.0, 0.3, 0.0), bed, false));
    for x in [-0.8, 0.8] {
        let wheel = Shape::Sphere { radius: kn_units::Meters::new(0.3) };
        model.bodies.push(body(20.0, DVec3::new(x, 0.3, 0.0), wheel, false));
        let wheel = model.bodies.len() - 1;
        let at = DVec3::new(x, 0.3, 0.0);
        let z = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        model.joints.push(JointDesc {
            parent: 1,
            child: wheel,
            kind: Kind::Hinge,
            anchor_parent: at - model.bodies[1].position,
            frame_parent: z,
            anchor_child: DVec3::ZERO,
            frame_child: z,
            stiffness: 0.0,
            damping: 0.0,
            friction: 0.0,
            limits: None,
            start: 0.0,
        });
    }
    model
}

/// The floor's lift on every body, N.
fn lift(solver: &Solver, bodies: usize) -> f64 {
    let index = solver.reaction_index();
    let mut loads: Vec<ReactionLoad> = Vec::new();
    let mut sum = 0.0;
    for i in 1..bodies {
        solver.indexed_loads(&index, i, &mut loads);
        sum += loads.iter().map(|l| l.force.y).sum::<f64>();
    }
    sum
}

/// A cart rolling at 5 m/s, its step made eight times longer and then short again: the floor carries the same weight
/// across each change, before the next step and after it, it rolls on at its speed within 1 mm/s, and it neither rises
/// nor sinks by 20 µm.
#[test]
fn a_change_of_step_leaves_the_forces_and_the_motion() {
    let mut solver = Solver::new(&cart(), Settings { cargo: false, ..Settings::default() });
    solver.settle(Solver::SETTLE_STEPS, Solver::STILL);
    let roll = |mut s: super::BodyState, i: usize| {
        s.velocity.x += 5.0;
        s.spin.z -= if i > 1 { 5.0 / 0.3 } else { 0.0 };
        (i, s)
    };
    let states: Vec<_> = (1..4).map(|i| roll(solver.body_state(i), i)).collect();
    solver.set_body_states(states);
    let height = solver.body_state(1).at.y;
    let weight = 240.0 * 9.806_65;
    for (step, count) in [(1.0 / 240.0, 60), (1.0 / 30.0, 30), (1.0 / 240.0, 60)] {
        let before = lift(&solver, 4);
        solver.set_step(step);
        let after = lift(&solver, 4);
        assert!((after - before).abs() < 1e-6 * weight, "{before} N read as {after} N");
        for k in 0..count {
            solver.step();
            let s = solver.body_state(1);
            assert!((s.velocity.x - 5.0).abs() < 1e-3, "step {k} of {step}: {} m/s", s.velocity.x);
            assert!((s.at.y - height).abs() < 20e-6, "step {k} of {step}: {:e} m", s.at.y - height);
            assert!((lift(&solver, 4) / weight - 1.0).abs() < 0.02, "step {k}: {} N", lift(&solver, 4));
        }
    }
}

/// A rolling cart's states put into a cart built afresh: the new one goes on beside it.
#[test]
fn a_cart_goes_on_from_its_states_in_a_solver_built_afresh() {
    let settings = Settings { cargo: false, ..Settings::default() };
    let mut a = Solver::new(&cart(), settings);
    a.settle(Solver::SETTLE_STEPS, Solver::STILL);
    let push: Vec<_> = (1..4)
        .map(|i| {
            let mut s = a.body_state(i);
            s.velocity.x = 2.0;
            s.spin.z = if i > 1 { -2.0 / 0.3 } else { 0.0 };
            (i, s)
        })
        .collect();
    a.set_body_states(push);
    for _ in 0..100 {
        a.step();
    }
    let mut b = Solver::new(&cart(), settings);
    b.set_body_states((1..4).map(|i| (i, a.body_state(i))));
    for i in 0..2 {
        assert!((a.joint_motion(i).1 - b.joint_motion(i).1).abs() < 1e-12);
    }
    for _ in 0..100 {
        a.step();
        b.step();
    }
    let (x, y) = (a.body_state(1), b.body_state(1));
    assert!((x.at - y.at).length() < 1e-5 && (x.velocity - y.velocity).length() < 1e-4, "{x:?}\n{y:?}");
}

/// A bed cut to its rear half lets a loose box fall where its front was, and still carries one on what is left.
#[test]
fn a_body_that_lost_its_end_no_longer_collides_there() {
    let mut model = cart();
    let mut loose = |x: f64| {
        let mut b = model.bodies[2];
        b.shape = Shape::Box { half_extents: DVec3::splat(0.1) };
        (b.position, b.group, b.mass) = (DVec3::new(x, 0.46, 0.0), 0, 5.0);
        model.bodies.push(b);
    };
    loose(0.5);
    loose(-0.5);
    let mut solver = Solver::new(&model, Settings { cargo: false, ..Settings::default() });
    let half = Shape::Box { half_extents: DVec3::new(0.5, 0.05, 0.4) };
    assert!(solver.set_shape(1, half, DVec3::new(-0.5, 0.0, 0.0)));
    for _ in 0..240 {
        solver.step();
    }
    let height = |i| solver.body_state(i).at.y;
    assert!(height(4) < 0.12 && height(5) > 0.4, "{} and {}", height(4), height(5));
}

/// A bed cut under a box that rests on it lets it fall: the pair's points were found on the bed as it was.
#[test]
fn a_box_falls_when_the_bed_under_it_is_cut() {
    let mut model = cart();
    let mut b = model.bodies[2];
    b.shape = Shape::Box { half_extents: DVec3::splat(0.1) };
    (b.position, b.group, b.mass) = (DVec3::new(0.5, 0.46, 0.0), 0, 5.0);
    model.bodies.push(b);
    let mut solver = Solver::new(&model, Settings { cargo: false, ..Settings::default() });
    for _ in 0..240 {
        solver.step();
    }
    assert!(solver.body_state(4).at.y > 0.4);
    let half = Shape::Box { half_extents: DVec3::new(0.5, 0.05, 0.4) };
    assert!(solver.set_shape(1, half, DVec3::new(-0.5, 0.0, 0.0)));
    for _ in 0..240 {
        solver.step();
    }
    assert!(solver.body_state(4).at.y < 0.12, "it stands at {}", solver.body_state(4).at.y);
}

/// The cart's bed is let fall, a wheel is spun up on its axle and then a bar in the wheel's place: the fall counts at the
/// pull of gravity, the round wheel's spin for nothing, and the bar's for its tip.
#[test]
fn what_quickens_is_what_is_seen_to_move() {
    let free = Settings { gravity: DVec3::ZERO, cargo: false, ..Settings::default() };
    let spun = |inertia: DVec3| {
        let mut model = cart();
        model.bodies[2].inertia = inertia;
        let mut s = Solver::new(&model, free);
        s.apply_moment(2, DVec3::Z * 20.0);
        s.step();
        s.quickening()
    };
    // Its axle is the world's z: 20 kg over 0.6 m, about 1 kg·m² to turn, or a bar of as much along x.
    let (round, bar) = (spun(DVec3::new(0.5, 0.5, 1.0)), spun(DVec3::new(0.02, 1.0, 1.0)));
    let reach = f64::sqrt(3.0 * 0.98 / 20.0).min(0.3);
    assert!(round < 0.6, "the bed alone gives way to the wheel's bearing: {round} m/s²");
    assert!((bar - round - 20.0 * reach).abs() < 0.6, "{bar} m/s² against {}", 20.0 * reach);

    let mut model = cart();
    model.bodies.truncate(2);
    model.joints.clear();
    model.bodies[1].position.y = 5.0;
    let mut s = Solver::new(&model, Settings { cargo: false, ..Settings::default() });
    s.step();
    let g = s.gravity().length();
    assert!((s.quickening() / g - 1.0).abs() < 1e-9, "{} m/s²", s.quickening());
}
