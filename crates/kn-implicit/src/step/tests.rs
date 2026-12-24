//! The step's tests: what an articulated body keeps after a contact pushes it out of an overlap, and a round pad that
//! falls flat.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, Model, Settings, Solver};

/// A floor and one loose 0.3 m cube of 18.9 kg, its bottom `depth` into the floor, at rest. Alone, it is the
/// articulated solve's body: its floor contact is three SPOOK rows (`assemble.rs`, `contact_rows`).
fn lone_cube_into_floor(depth: f64) -> Model {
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
    model.bodies.push(BodyDesc {
        mass,
        inertia: DVec3::splat(mass * (0.3 * 0.3 + 0.3 * 0.3) / 12.0),
        position: DVec3::new(0.0, 0.15 - depth, 0.0),
        rotation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        angular_velocity: DVec3::ZERO,
        shape: Shape::Box { half_extents: DVec3::splat(0.15) },
        friction: 0.6,
        group: 0,
        fixed: false,
        collides: true,
    });
    model
}

#[test]
fn an_articulated_box_pushed_out_of_the_floor_is_not_thrown_clear() {
    // Issue #101. SPOOK restores a violation `g` at `4 / (h (1 + 4d))` (Lacoursière, 2007): 107 /s at h = 1/240 s,
    // d = 2, so 5 mm of overlap is pushed out at 0.53 m/s. Kept as the cube's velocity, that speed carries it
    // ballistically about `v² / 2g` clear once the contact lets go: 8.7 mm. The push is there to move the cube, not
    // to keep: with the overlap beyond the 0.5 mm slop moved by and not kept (the split impulse of Catto, "Solver2D",
    // 2024; Coumans, Bullet's split-impulse threshold), what it keeps is at most `107 /s × 0.5 mm` = 0.054 m/s,
    // `v² / 2g` = 0.15 mm. So it must never rise more than 1 mm clear, and end at rest on the floor within 1 mm.
    let mut solver = Solver::new(&lone_cube_into_floor(0.005), Settings::default());
    let mut highest = f64::NEG_INFINITY;
    for _ in 0..240 {
        solver.step();
        let (x, _) = solver.body_pose(1);
        highest = highest.max(x.y - 0.15);
    }
    let (x, _) = solver.body_pose(1);
    let (v, w) = solver.body_velocity(1);
    eprintln!("deep cube: rose {:.3} mm clear at most, ended {:.3} mm", highest * 1e3, (x.y - 0.15) * 1e3);
    assert!(highest < 1e-3, "the cube rose {:.2} mm clear of the floor", highest * 1e3);
    assert!((x.y - 0.15).abs() < 1e-3, "the cube ended {:.2} mm off the floor", (x.y - 0.15) * 1e3);
    assert!(v.length() < 1e-3 && w.length() < 1e-2, "the cube still moves: v {v:?}, w {w:?}");
}

/// A crane's float pad, a disc 0.8 m across and 0.1 m thick of 395 kg, let go tipped 2 degrees on its rim, falls flat:
/// in a second it lies within 0.1 mm of its floor all round, still. Held up by the one lowest point of its rim, as it
/// was, it went on round it.
#[test]
fn a_tipped_pad_falls_flat() {
    let mut model = lone_cube_into_floor(0.0);
    let tip = 2.0_f64.to_radians();
    let pad = model.bodies.last_mut().unwrap();
    let (r, half) = (0.4, 0.05);
    pad.mass = 395.0;
    // Its axis is its x: m r² / 2 about it, m (3 r² + (2 half)²) / 12 across it.
    let across = 395.0 * (3.0 * r * r + 4.0 * half * half) / 12.0;
    pad.inertia = DVec3::new(395.0 * r * r / 2.0, across, across);
    pad.shape = Shape::Cylinder { half_length: kn_units::Meters::new(half), radius: kn_units::Meters::new(r) };
    pad.rotation = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2 - tip);
    pad.position = DVec3::Y * (half * tip.cos() + r * tip.sin());
    let mut s = Solver::new(&model, Settings::default());
    for _ in 0..240 {
        s.step();
    }
    let (at, turn) = s.body_pose(1);
    let low = (at.y - half) - r * (turn * DVec3::X).with_y(0.0).length();
    assert!(low.abs() < 1e-4 && (at.y - half).abs() < 1e-4, "{low} m, its middle {} m", at.y - half);
    assert!(s.body_velocity(1).1.length() < 1e-3, "{:?}", s.body_velocity(1));
}
