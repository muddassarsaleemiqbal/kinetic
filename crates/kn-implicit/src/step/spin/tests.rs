//! Parts that turn fast against what theory gives.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::model::{JointDesc, Kind};
use crate::{BodyDesc, Model, Settings, Solver};

/// A body of `mass` whose anchor at `from` its centre is joined to the ground at the origin.
fn hung(mass: f64, inertia: DVec3, from: DVec3, kind: Kind) -> Model {
    let body = |position: DVec3, fixed: bool| BodyDesc {
        mass,
        inertia,
        position,
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Sphere { radius: kn_units::Meters::new(0.01) },
        friction: 0.0,
        group: 1,
        fixed,
        collides: false,
    };
    let mut model = Model { bodies: vec![body(DVec3::ZERO, true), body(-from, false)], ..Model::default() };
    let z = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    model.joints.push(JointDesc {
        parent: 0,
        child: 1,
        kind,
        anchor_parent: DVec3::ZERO,
        frame_parent: z,
        anchor_child: from,
        frame_child: z,
        stiffness: 0.0,
        damping: 0.0,
        friction: 0.0,
        limits: None,
        start: 0.0,
    });
    model
}

/// A 2.5 kg bar of 0.0087 kg m² swung about an end 0.1 m from its middle by 2 N m reaches `M t / I = 59.3 rad/s` in a second, `I`
/// about the end. What keeps a light part under a heavy load steady stood in as an inertia at rest, a brake: driven harder
/// it went no faster than 49 rad/s.
#[test]
fn a_swung_bar_goes_as_fast_as_it_is_driven() {
    let mut s = Solver::new(
        &hung(2.5, DVec3::splat(0.0087), DVec3::X * -0.1, Kind::Hinge),
        Settings { gravity: DVec3::ZERO, ..Settings::default() },
    );
    s.set_drive(0, 2.0, 0.0);
    for _ in 0..240 {
        s.step();
    }
    let turning = s.body_velocity(1).1.z;
    let expected = 2.0 / (0.0087 + 2.5 * 0.01);
    assert!((turning / expected - 1.0).abs() < 0.01, "{turning} rad/s, expected {expected}");
}

/// A 10 kg disc of 0.15 m on a ball joint 25 mm from its middle, its axle level, spun at 200 rad/s, goes round it at
/// `m g l / (I ω)`, 0.109 rad/s, and stays up (Goldstein, *Classical Mechanics*, 3rd ed., section 5.7, the fast top). Its turn
/// taken at the step's end, its nod was damped away and it fell.
#[test]
fn a_fast_top_goes_round_and_stays_up() {
    let (spun, across) = (0.5 * 10.0 * 0.0225, 10.0 * (3.0 * 0.0225 + 0.0004) / 12.0);
    let mut model = hung(10.0, DVec3::new(spun, across, across), DVec3::X * -0.025, Kind::Ball);
    model.bodies[1].angular_velocity = DVec3::X * 200.0;
    let settings = Settings::default();
    let expected = 10.0 * settings.gravity.length() * 0.025 / (spun * 200.0);
    let mut s = Solver::new(&model, settings);
    for _ in 0..480 {
        s.step();
    }
    let (at, _) = s.body_pose(1);
    let round = kn_math::det::atan2(at.z, at.x).abs() / 2.0;
    assert!((round / expected - 1.0).abs() < 0.05, "it goes round at {round} rad/s, expected {expected}");
    assert!(at.y.abs() < 1e-3 && (s.body_velocity(1).1.length() - 200.0).abs() < 0.1, "at {at}");
}

/// A shaft of a crank's 0.2 kg m² (0.11 across) in its bearing, struck so that its axle would lean at 1 rad/s, runs true again and
/// loses none of its turning, from 1,000 to 30,000 r/min: 0.44 to 13 radians a step, and its bearing reads every turn of it. Where its spin carried its axle round, what
/// the bearing put right was elsewhere at the step's end, and above 3,000 r/min it leant further each step.
#[test]
fn a_shaft_runs_true_however_fast_it_turns() {
    for rpm in [1_000.0, 3_000.0, 4_000.0, 6_000.0, 14_400.0, 30_000.0] {
        let mut model = hung(1.0, DVec3::new(0.11, 0.11, 0.2), DVec3::ZERO, Kind::Hinge);
        let turning = rpm * core::f64::consts::PI / 30.0;
        model.bodies[1].angular_velocity = DVec3::new(1.0, 0.0, turning);
        let mut s = Solver::new(&model, Settings::default());
        for _ in 0..480 {
            s.step();
        }
        let (w, leant) = (s.body_velocity(1).1, (s.body_pose(1).1 * DVec3::Z).cross(DVec3::Z).length());
        assert!(
            (w.z / turning - 1.0).abs() < 1e-5 && w.x.hypot(w.y) < 1e-6 && leant < 1e-9,
            "{rpm} r/min: {w}, {leant}"
        );
        let turned = s.joint_motion(0).0.abs();
        assert!((turned / (2.0 * turning) - 1.0).abs() < 1e-4, "{rpm} r/min: read as {turned} rad in 2 s");
    }
}

/// The same disc in light gimbals, yaw about the vertical and pitch about the level, goes round at `m g l / (I ω)` over two seconds and
/// hardly nods, in one step however far it turns in it: at 400 rad/s 1.7 radians, or 6.7 at a quarter of the rate, and at 4,000 rad/s 17.
/// Its spin left behind in the world while its axle moved, each step fed the nod, and it tumbled within twenty.
#[test]
fn a_wheel_in_light_gimbals_does_not_tumble() {
    let (spun, across) = (0.5 * 10.0 * 0.0225, 10.0 * (3.0 * 0.0225 + 0.0004) / 12.0);
    for (hz, fast, near) in [(240, 400.0, 1e-3), (60, 400.0, 0.03), (240, 4000.0, 0.02)] {
        let mut model = hung(0.5, DVec3::splat(1.3e-4), DVec3::ZERO, Kind::Hinge);
        let y = DQuat::from_rotation_arc(DVec3::X, DVec3::Y);
        (model.joints[0].frame_parent, model.joints[0].frame_child) = (y, y);
        let (gimbal, first) = (model.bodies[1], model.joints[0]);
        let z = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        model.joints.push(JointDesc { parent: 1, child: 2, frame_parent: z, frame_child: z, ..first });
        let (lever, x) = (DVec3::X * 0.025, DQuat::IDENTITY);
        let frames = JointDesc { frame_parent: x, frame_child: x, ..first };
        model.joints.push(JointDesc { parent: 2, child: 3, anchor_parent: lever, ..frames });
        model.bodies.push(gimbal);
        let inertia = DVec3::new(spun, across, across);
        let angular_velocity = DVec3::X * fast;
        model.bodies.push(BodyDesc { mass: 10.0, inertia, position: lever, angular_velocity, ..gimbal });
        let settings = Settings { step: 1.0 / f64::from(hz), ..Settings::default() };
        let expected = 10.0 * settings.gravity.length() * 0.025 / (spun * fast);
        let mut s = Solver::new(&model, settings);
        let mut low: f64 = 0.0;
        for _ in 0..2 * hz {
            s.step();
            low = low.max(s.body_pose(3).0.y.abs());
        }
        let (at, _) = s.body_pose(3);
        let round = kn_math::det::atan2(at.z, at.x).abs() / 2.0;
        assert!((round / expected - 1.0).abs() < near, "{hz} Hz, {fast}: {round} rad/s round, expected {expected}");
        assert!(low < 2e-4 && (s.body_velocity(3).1.length() / fast - 1.0).abs() < 1e-4, "it nodded {low} m");
    }
}
