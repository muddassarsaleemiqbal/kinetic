//! A brake put on a weighted arm and eased off, a sprung slide that turns back, and pins that nothing leads until something does.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, JointDesc, Kind, Model, Settings, Solver};

fn body(mass: f64, position: DVec3, fixed: bool) -> BodyDesc {
    BodyDesc {
        mass,
        inertia: DVec3::splat(0.1),
        position,
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Box { half_extents: DVec3::splat(0.05) },
        friction: 0.5,
        group: 1,
        fixed,
        collides: false,
    }
}

/// 10 kg at the end of a level metre of arm asks 98.07 N·m of its brake. One of 200 N·m bears just that and the arm does
/// not turn; eased to 50 N·m it gives its 50 as the arm sinks; put on again it stops the arm where it is.
///
/// It is the same arm whether its angle is given or, as for a hinge that closes a loop, read off its bodies.
#[test]
fn a_brake_bears_what_is_asked_and_slides_past_its_grip() {
    braked(0.0);
    braked(f64::NAN);
}

fn braked(start: f64) {
    // The hinge's axis, its frame's x, along z.
    let turned = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let hinge = JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Hinge,
        anchor_parent: DVec3::ZERO,
        frame_parent: turned,
        anchor_child: -DVec3::X,
        frame_child: turned,
        stiffness: 0.0,
        damping: 0.0,
        friction: 0.0,
        limits: None,
        start,
    };
    let bodies = vec![body(0.0, DVec3::Y, true), body(10.0, DVec3::new(1.0, 1.0, 0.0), false)];
    let mut s = Solver::new(&Model { bodies, joints: vec![hinge], ..Model::default() }, Settings::default());
    let run = |s: &mut Solver, steps: usize| (0..steps).for_each(|_| s.step());
    let asked = 10.0 * s.gravity().length();
    s.set_joint_friction(0, 200.0);
    run(&mut s, 60);
    assert!((s.friction_borne(0) / asked - 1.0).abs() < 1e-3, "{} of {asked}", s.friction_borne(0));
    assert!((s.joint_force(0).length() / asked - 1.0).abs() < 1e-3);
    assert!(s.joint_motion(0).1.abs() < 1e-9);
    s.set_joint_friction(0, 50.0);
    run(&mut s, 24);
    // (98.07 - 50) N·m on 10.1 kg·m² for 0.1 s.
    let rate = s.joint_motion(0).1.abs();
    assert!((rate / ((asked - 50.0) / 10.1 * 0.1) - 1.0).abs() < 0.03, "{rate} rad/s");
    assert!((s.friction_borne(0) - 50.0).abs() < 1e-9);
    s.set_joint_friction(0, 1e4);
    run(&mut s, 6);
    let stopped = s.joint_motion(0);
    run(&mut s, 60);
    let after = s.joint_motion(0);
    assert!(stopped.1.abs() < 1e-5 && (after.0 - stopped.0).abs() < 1e-7, "{stopped:?}, then {after:?}");
}

/// 100 kg on a spring of 1 MN/m (16 Hz) let go 10 mm off its rest, with 100 N of dry friction: where it turns back the
/// spring asks 10 kN, and no step's friction gives more than its 100. It once stopped the slide dead there for a step
/// with all that was asked, and a stiffer one every other step, so that it never came to rest. It loses 4 F / k = 0.4 mm
/// a swing (Den Hartog, *Mechanical Vibrations*, 4th ed., 1956, section 8.6): 25 swings, 1.6 s, to come to rest.
#[test]
fn a_slide_that_turns_back_is_not_held_past_its_friction() {
    let slide = JointDesc {
        parent: 0,
        child: 1,
        kind: Kind::Slider,
        anchor_parent: DVec3::ZERO,
        frame_parent: DQuat::IDENTITY,
        anchor_child: DVec3::ZERO,
        frame_child: DQuat::IDENTITY,
        stiffness: 1e6,
        damping: 0.0,
        friction: 100.0,
        limits: None,
        start: 0.01,
    };
    let bodies = vec![body(0.0, DVec3::ZERO, true), body(100.0, DVec3::X * 0.01, false)];
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let mut s = Solver::new(&Model { bodies, joints: vec![slide], ..Model::default() }, settings);
    let (mut most, mut turns, mut last) = (0.0_f64, 0, 0.0);
    for _ in 0..480 {
        s.step();
        let rate = s.joint_motion(0).1;
        turns += u32::from(rate * last < 0.0);
        last = rate;
        most = most.max(s.friction_borne(0));
    }
    assert!(turns >= 40 && most < 100.0 * (1.0 + 1e-6), "{most} N over {turns} turns");
    // At rest within the 0.1 mm either side of its spring's rest that its friction holds.
    let (at, rate) = s.joint_motion(0);
    assert!(rate.abs() < 1e-6 && at.abs() < 1e-4 * 1.01, "{at} m, {rate} m/s");
}

/// A pin that nothing holds, slows or drives has no row for its turning. A chain of three swings bit for bit as one whose pins have
/// it from the start, before one of them is driven and after.
#[test]
fn a_pin_without_its_idle_row_swings_as_with_it() {
    let turned = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut model = Model { bodies: vec![body(0.0, DVec3::ZERO, true)], ..Model::default() };
    for k in 0..3_u32 {
        model.bodies.push(body(4.0, DVec3::new(f64::from(k) + 0.5, 0.0, 0.0), false));
        let [parent, child] = [k, k + 1].map(|i| usize::try_from(i).unwrap());
        model.joints.push(JointDesc {
            parent,
            child,
            kind: Kind::Hinge,
            anchor_parent: DVec3::X * if k == 0 { 0.0 } else { 0.5 },
            frame_parent: turned,
            anchor_child: DVec3::X * -0.5,
            frame_child: turned,
            stiffness: 0.0,
            damping: 0.0,
            friction: 0.0,
            limits: None,
            start: 0.0,
        });
    }
    let [mut bare, mut whole] = [Solver::new(&model, Settings::default()), Solver::new(&model, Settings::default())];
    whole.joints.iter_mut().for_each(|j| j.freed = true);
    for (steps, rows) in [(100, 15), (100, 16)] {
        for s in [&mut bare, &mut whole] {
            s.set_drive(1, if rows == 16 { 30.0 } else { 0.0 }, 0.0);
            (0..steps).for_each(|_| s.step());
        }
        assert_eq!((bare.size().0, whole.size().0), (18 + rows, 36));
        for i in 1..4 {
            assert_eq!(bare.body_state(i), whole.body_state(i), "body {i} with {rows} rows");
        }
    }
}
