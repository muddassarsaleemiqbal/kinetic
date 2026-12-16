//! The face sweeps' tests.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, Model, Settings, Solver};

use super::project_friction;

#[test]
fn friction_ellipsoid_keeps_sticking_and_projects_sliding_onto_boundary() {
    // Strictly inside limit surface: unchanged.
    let (f1, f2, tw) = project_friction(3.0, 4.0, 0.5, 10.0, 2.0, true);
    assert_eq!((f1, f2, tw), (3.0, 4.0, 0.5));
    // Outside limit surface: projected radially onto `(f1²+f2²)/fmax² + tw²/tmax² = 1`.
    let (f1, f2, tw) = project_friction(12.0, 9.0, 3.0, 10.0, 2.0, true);
    let q = (f1 * f1 + f2 * f2) / (10.0 * 10.0) + (tw * tw) / (2.0 * 2.0);
    assert!((q - 1.0).abs() < 1e-12, "projected point not on ellipsoid: q={q}");
    // Non-twisting face drops twist and clamps 2D disk.
    let (f1, f2, tw) = project_friction(8.0, 6.0, 5.0, 5.0, 0.0, false);
    assert_eq!(tw, 0.0);
    assert!((f1.hypot(f2) - 5.0).abs() < 1e-12);
}

#[test]
fn spinning_cube_on_ground_is_stopped_by_face_twist_friction() {
    let mut model = Model::default();
    let half = DVec3::splat(0.15);
    let mass = 18.9;
    let inertia = DVec3::splat(mass * (0.3 * 0.3 + 0.3 * 0.3) / 6.0);
    // Fixed floor box + loose spinning cube sitting on it.
    model.bodies.push(BodyDesc {
        mass: 0.0,
        inertia: DVec3::ZERO,
        position: DVec3::new(0.0, -0.5, 0.0),
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Box { half_extents: DVec3::new(10.0, 0.5, 10.0) },
        friction: 0.6,
        group: 0,
        fixed: true,
        collides: true,
    });
    model.bodies.push(BodyDesc {
        mass,
        inertia,
        position: DVec3::new(0.0, 0.15, 0.0),
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::new(0.0, 4.0, 0.0),
        shape: Shape::Box { half_extents: half },
        friction: 0.6,
        group: 0,
        fixed: false,
        collides: true,
    });
    let mut solver = Solver::new(&model, Settings::default());
    for _ in 0..240 {
        solver.step();
    }
    let (_, w) = solver.body_velocity(1);
    assert!(w.y.abs() < 0.05, "twist friction should stop spinning cube, got wy={}", w.y);
}

/// A floor and two loose 0.3 m cubes of 18.9 kg on it, 2 m apart, their bottoms `depth` into the floor, at rest (two,
/// so that the pair sweeps solve them: a lone body is the articulated solver's).
fn cube_into_floor(depth: f64) -> Model {
    let mut model = Model::default();
    let mass = 18.9;
    model.bodies.push(BodyDesc {
        mass: 0.0,
        inertia: DVec3::ZERO,
        position: DVec3::new(0.0, -0.5, 0.0),
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Box { half_extents: DVec3::new(10.0, 0.5, 10.0) },
        friction: 0.6,
        group: 0,
        fixed: true,
        collides: true,
    });
    for x in [0.0, 2.0] {
        model.bodies.push(BodyDesc {
            mass,
            inertia: DVec3::splat(mass * (0.3 * 0.3 + 0.3 * 0.3) / 12.0),
            position: DVec3::new(x, 0.15 - depth, 0.0),
            rotation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::ZERO,
            shape: Shape::Box { half_extents: DVec3::splat(0.15) },
            friction: 0.6,
            group: 0,
            fixed: false,
            collides: true,
        });
    }
    model
}

#[test]
fn a_box_pushed_out_of_the_floor_keeps_none_of_the_push_as_speed() {
    // Two cubes, each 5 mm into the floor, at rest. The pair sweeps push each one out with the position correction
    // `β (d − slop) / h` = 0.25 × 4.5 mm × 240 Hz = 0.27 m/s upward. That speed is there to move the cube, not to
    // keep: left in its velocity it is energy the cube never had, and in a pile it comes back as jitter. The soft
    // step's relax pass (Catto, "Solver2D", 2024; Box2D v3's solve and relax stages) moves the bodies with the
    // pushed velocity and then solves again without the push, so the speed the cube keeps is only what stops it
    // against the floor: after one step it must keep under 1 cm/s, and after a second it must have risen out of the
    // overlap (the 0.27 m/s for 1/240 s is 1.1 mm) and end at rest within 1 mm of the floor's 0.5 mm slop.
    let mut solver = Solver::new(&cube_into_floor(0.005), Settings::default());
    solver.step();
    let (v, _) = solver.body_velocity(1);
    assert!(v.length() < 0.01, "the cube kept {:.3} m/s of the push", v.length());
    for _ in 0..239 {
        solver.step();
    }
    let (x, _) = solver.body_pose(1);
    let (v, w) = solver.body_velocity(1);
    assert!((x.y - 0.15 + 5e-4).abs() < 1e-3, "the cube ended {:.2} mm off the floor", (x.y - 0.15) * 1e3);
    assert!(v.length() < 1e-3 && w.length() < 1e-2, "the cube still moves: v {v:?}, w {w:?}");
}
