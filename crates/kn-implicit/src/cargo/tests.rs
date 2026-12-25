//! Cargo merged onto a sliding bed: it rides, splits past what its patch holds, and takes pushes and a change of its mass
//! as the bed's own load.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::tests::{body, run};
use crate::{JointDesc, Kind, Model, Settings, Solver};

/// A bed of 100 kg, `kind` along or about x, its top 1.05 m up, `turned` so.
fn bed(kind: Kind, turned: DQuat) -> Model {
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
        kind,
        anchor_parent: DVec3::new(0.0, 1.0, 0.0),
        frame_parent: turned,
        anchor_child: DVec3::ZERO,
        frame_child: turned,
        stiffness: 0.0,
        damping: 0.0,
        friction: 0.0,
        limits: None,
        start: 0.0,
    });
    m
}

/// A crate of 10 kg and 0.3 m standing `level` crates up on the bed.
fn put_crate(m: &mut Model, level: f64) {
    let mut c = body(10.0, DVec3::new(0.0, 1.201 + 0.301 * level, 0.0), false);
    c.shape = Shape::Box { half_extents: DVec3::splat(0.15) };
    c.inertia = DVec3::splat(10.0 * 0.09 / 6.0);
    c.friction = 0.4;
    c.collides = true;
    m.bodies.push(c);
}

/// A bed that slides, a crate merged on it.
fn laden() -> Solver {
    let mut m = bed(Kind::Slider, DQuat::IDENTITY);
    put_crate(&mut m, 0.0);
    let mut s = Solver::new(&m, Settings::default());
    run(&mut s, 0.6);
    assert_eq!(s.cargo_counts().0, 1, "the crate should have merged onto its bed");
    s
}

/// P5 dynamic cargo merging in `kn-implicit`: a loose crate resting on a sliding articulated bed merges into the bed's
/// composite spatial inertia, rides with it under gentle acceleration, and splits to slide once pushed past `μ g`.
#[test]
fn merged_cargo_rides_on_bed_and_splits_past_mu_g() {
    let mut s = laden();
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
    let mut m = bed(Kind::Slider, DQuat::IDENTITY);
    for level in [0.0, 1.0, 2.0] {
        put_crate(&mut m, level);
    }
    let mut s = Solver::new(&m, Settings::default());
    // Resting within a few steps, each crate is still for 0.25 s by about 0.3 s; scans come every 8 steps (1/30 s).
    run(&mut s, 0.4);
    assert_eq!(s.cargo_counts().0, 3, "the whole stack should have merged by 0.4 s");
    let top = s.body_pose(4).0.y;
    assert!(
        (top - 1.8).abs() < 1e-3,
        "the top crate's middle stands at {top} m, two and a half crates over a bed at 1.05 m"
    );
    run(&mut s, 0.5);
    assert!((s.body_pose(4).0.y - top).abs() < 1e-4, "the merged stack should hold still on its bed");
}

/// A push of 20 N on the merged crate moves all 110 kg at 20 / 110 m/s² and leaves it where it stands, since its patch holds
/// `μ m g` = 39 N; one of 80 N slides it off, and the bed takes its friction alone.
#[test]
fn a_push_on_merged_cargo_goes_through_its_patch() {
    let mut s = laden();
    let push = |s: &mut Solver, force: f64, steps: usize| {
        for _ in 0..steps {
            let at = s.body_pose(2).0;
            s.apply_force(2, DVec3::X * force, at);
            s.step();
        }
    };
    push(&mut s, 20.0, 72);
    let v = s.body_velocity(1).0.x;
    assert!((v - 0.3 * 20.0 / 110.0).abs() < 1e-3, "pushed for 0.3 s it goes at {v}");
    assert_eq!(s.cargo_counts().0, 1, "its patch holds that");
    push(&mut s, 80.0, 48);
    assert_eq!(s.cargo_counts().0, 0, "its patch does not hold 80 N");
    let (bed, slid) = (s.body_velocity(1).0.x - v, s.body_velocity(2).0.x);
    assert!((bed - 0.2 * 39.2 / 100.0).abs() < 0.015 && slid > 0.6, "the bed gained {bed}, the crate goes at {slid}");
}

/// A merged crate that is filled to 50 kg is 50 kg to its bed at once: 200 N moves the 150 kg at 4 / 3 m/s².
#[test]
fn merged_cargo_that_is_filled_weighs_more() {
    let mut s = laden();
    s.set_mass(2, 50.0, DVec3::splat(50.0 * 0.09 / 6.0));
    s.set_drive(0, 200.0, 0.0);
    run(&mut s, 0.3);
    let v = s.body_velocity(1).0.x;
    assert_eq!(s.cargo_counts().0, 1, "it still rides");
    assert!((v - 0.4).abs() < 2e-3, "it goes at {v} m/s after 0.3 s");
}

/// A crate on a turntable's middle has its share of the turning once, merged or not: `(I_bed + I_crate) ω² / 2`, beside
/// what both stand up at.
#[test]
fn merged_cargo_turns_with_its_energy_once() {
    let mut m = bed(Kind::Hinge, DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2));
    put_crate(&mut m, 0.0);
    for b in &mut m.bodies[1..] {
        b.angular_velocity = DVec3::Y * 0.5;
    }
    let mut s = Solver::new(&m, Settings::default());
    run(&mut s, 0.6);
    assert_eq!(s.cargo_counts().0, 1, "the crate should have merged onto the table");
    let w = s.body_velocity(1).1.y;
    let up = 9.806_65 * (100.0 * s.body_pose(1).0.y + 10.0 * s.body_pose(2).0.y);
    let turning = s.energy() - up;
    assert!((turning - 0.5 * 10.15 * w * w).abs() < 1e-6, "{turning} J at {w} rad/s");
}
