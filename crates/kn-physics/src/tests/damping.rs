//! A body's damping (`world/damping.rs`): backward Euler on the body's motion, so each step is
//! `(M + h C) v₁ = M v₀ + h F` (Hairer and Wanner, *Solving Ordinary Differential Equations II*, 2nd ed., 1996,
//! section IV.3), stable however stiff the damping, and a pushed body settles at the speed where the damping takes
//! the whole push, `F / c`. Each against that hand calculation.

use kn_math::{DMat3, DQuat, DVec3};

use super::joint_here;
use crate::{BodyDamping, BodyDesc, BodyId, JointKind, Material, Pose, Settings, Shape, World};

/// A 0.2 m steel cube at 5 m under `gravity`, turned by `turn`, moving at `v` and turning at `w`: the world, the cube,
/// its mass and its principal inertia.
fn cube(gravity: DVec3, turn: DQuat, v: DVec3, w: DVec3) -> (World, BodyId, f64, f64) {
    let mut world = World::new(Settings { gravity, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let mass = crate::MassProperties::of(&shape, &Material::STEEL);
    let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::Y * 5.0, turn));
    d.velocity = v;
    d.angular_velocity = w;
    let body = world.add_body(&d).unwrap();
    (world, body, mass.mass.value(), mass.inertia[2].value())
}

/// Damping along one axis of the body's own, `c`, as stiff as the light plate's in a current (`c h / m` = 21,
/// `air-water.md` §1), on a 62.8 kg cube moving at 3 m/s along it: each step takes its speed to `v / (1 + c h / m)`,
/// its sign kept (explicit Euler's `1 − c h / m` = −20 would flip it and grow twentyfold). The cube is turned a
/// quarter turn about y, so its own x axis is world −z: pushed by 100 N along world x and z from there, it gains
/// `F h / m` along x, undamped, and `(m v + F h) / (m + c h)` along z. To 1e-9 relative.
#[test]
fn stiff_damping_slows_a_body_along_its_own_axis_without_overshoot() {
    let turn = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
    let (mut w, body, m, _) = cube(DVec3::ZERO, turn, DVec3::Z * -3.0, DVec3::ZERO);
    let h = w.settings().step.value();
    let c = 21.0 * m / h;
    let linear = DMat3::from_diagonal(DVec3::new(c, 0.0, 0.0));
    assert!(w.set_body_damping(body, BodyDamping { linear, ..BodyDamping::NONE }));
    let mut want = -3.0;
    for _ in 0..3 {
        w.step();
        want /= 1.0 + c * h / m;
        let (v, _) = w.velocity(body).unwrap();
        assert!((v.z - want).abs() < 1e-9 * want.abs(), "{} against {want}", v.z);
        assert!(v.x.abs() < 1e-12 && v.y.abs() < 1e-12, "{v}");
    }
    let at = w.pose(body).unwrap().position;
    w.apply_force(body, DVec3::new(100.0, 0.0, 100.0), at);
    w.step();
    let (v, _) = w.velocity(body).unwrap();
    let (along, across) = (100.0 * h / m, (m * want + 100.0 * h) / (m + c * h));
    assert!((v.x - along).abs() < 1e-9 * along, "{} against {along}", v.x);
    assert!((v.z - across).abs() < 1e-9 * across.abs(), "{} against {across}", v.z);
}

/// Under its own weight a cube damped at 500 N·s/m along every axis falls ever slower toward `m g / c` (the time constant
/// `m / c` is 0.13 s), never past it, and holds it once there: to 1e-9 after 8 s. Turning at 0.1 rad/s about z with
/// angular damping `d` = 4 N·m·s/rad, it slows by `I / (I + h d)` a step (the gyroscopic term is zero for a cube),
/// to 1e-9. (Damped along its own y alone, the turn it makes before it stops, 0.01 rad, tilts that axis and raises
/// the terminal speed by `1 / cos² θ`, 1e-4: the damping is the body's, not the world's.)
#[test]
fn a_damped_body_falls_at_its_terminal_speed_and_stops_turning() {
    let g = Settings::default().gravity.y;
    let (mut w, body, m, i) = cube(DVec3::Y * g, DQuat::IDENTITY, DVec3::ZERO, DVec3::Z * 0.1);
    let (c, d) = (500.0, 4.0);
    let (linear, angular) = (DMat3::from_diagonal(DVec3::splat(c)), DMat3::from_diagonal(DVec3::splat(d)));
    // A third of it its wings', the rest its hull's: it feels the sum.
    let share = |s: f64| BodyDamping { linear: linear * s, angular: angular * s, ..BodyDamping::NONE };
    assert!(w.set_body_damping(body, share(1.0 / 3.0)) && w.set_body_drag(body, share(2.0 / 3.0)));
    let h = w.settings().step.value();
    let terminal = g * m / c;
    let mut spin = 0.1;
    let mut last = 0.0;
    for _ in 0..1920 {
        w.step();
        let (v, omega) = w.velocity(body).unwrap();
        assert!(v.y <= last && v.y >= terminal, "{} after {last}, terminal {terminal}", v.y);
        last = v.y;
        spin *= i / (i + h * d);
        assert!((omega.z - spin).abs() <= 1e-9 * spin, "{} against {spin}", omega.z);
    }
    assert!((last - terminal).abs() < 1e-9 * terminal.abs(), "{last} against {terminal}");
}

/// Two 1 kg cubes 0.1 m across welded side by side along x in no gravity, the one at `+d` (0.05 m) damped along y
/// at `c` = 2000 N·s/m, pushed from rest by 100 N along y at their common centre for a step. The damping acts at
/// that cube's centre, so it slows the pair and turns it: with `s = v + d ω` the damped cube's speed,
/// `2 m v = h (F − c s)` and `I ω = −h c d s` (`I = 2 (m a²/6 + m d²)`), so `s = (h F / 2m) / (1 + h c / 2m +
/// h c d² / I)`. The same as one composite link and as a tree of two links, to 1e-4 relative: the pair turns 5.7 mrad
/// in the step and its damping, the body's own, turns with it through the Runge-Kutta stages, a difference of order
/// `ω h · h c / m` from this sum at the start's pose (measured 3.6e-5 on both paths, falling with `c` as that does).
#[test]
fn damping_on_one_of_two_welded_bodies_slows_and_turns_the_pair() {
    let (m, d, c, f) = (1.0, 0.05, 2000.0, 100.0);
    let inertia = 2.0 * (m * 0.01 / 6.0 + m * d * d);
    for composites in [true, false] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        w.set_composites(composites);
        let kg = Material { density: kn_units::KilogramsPerCubicMeter::new(1000.0), ..Material::STEEL };
        let mut cube = |x: f64| {
            let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), kg, Pose::at(DVec3::X * x));
            w.add_body(&desc).unwrap()
        };
        let (a, b) = (cube(-d), cube(d));
        let weld = joint_here(&w, JointKind::Fixed, a, b, DVec3::ZERO, DVec3::X);
        w.add_joint(a, b, &weld).unwrap();
        let linear = DMat3::from_diagonal(DVec3::Y * c);
        assert!(w.set_body_damping(b, BodyDamping { linear, ..BodyDamping::NONE }));
        w.apply_force(a, DVec3::Y * f, DVec3::ZERO);
        w.step();
        let h = w.settings().step.value();
        let s = (h * f / (2.0 * m)) / (1.0 + h * c / (2.0 * m) + h * c * d * d / inertia);
        let omega = -h * c * d * s / inertia;
        let v = s - d * omega;
        let (va, wa) = w.velocity(a).unwrap();
        let (vb, _) = w.velocity(b).unwrap();
        assert!((vb.y - s).abs() < 1e-4 * s, "composites {composites}: {} against {s}", vb.y);
        assert!(
            (va.y - (v - d * omega)).abs() < 1e-4 * v,
            "composites {composites}: {} against {}",
            va.y,
            v - d * omega
        );
        assert!((wa.z - omega).abs() < 1e-4 * omega.abs(), "composites {composites}: {} against {omega}", wa.z);
    }
}

/// A damping that would feed the motion (negative along x) or is not symmetric is refused and counted, and changes
/// nothing: the body keeps its speed.
#[test]
fn a_damping_that_is_not_symmetric_and_positive_is_refused() {
    let (mut w, body, _, _) = cube(DVec3::ZERO, DQuat::IDENTITY, DVec3::X, DVec3::ZERO);
    let refused = w.refused();
    let linear = DMat3::from_diagonal(DVec3::new(-1.0, 0.0, 0.0));
    assert!(!w.set_body_damping(body, BodyDamping { linear, ..BodyDamping::NONE }));
    let mut angular = DMat3::from_diagonal(DVec3::ONE);
    angular.y_axis.x = 0.5;
    assert!(!w.set_body_damping(body, BodyDamping { angular, ..BodyDamping::NONE }));
    assert_eq!(w.refused(), refused + 2);
    w.step();
    assert!((w.velocity(body).unwrap().0 - DVec3::X).length() < 1e-12);
}
