//! A bushing: a joint free in all six directions, each sprung and damped (plan 1.06; decisions §125). Each test checks
//! it against a hand calculation: a mass on a spring sags `m g / k` and rings at `√(k / m)` (any dynamics text, for
//! instance Meriam and Kraige, *Engineering Mechanics: Dynamics*, 8th ed., 2015, section 8/2), and a joint between two
//! free bodies moves no momentum in or out of them.

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter};

use super::joint_here;
use crate::{BodyDesc, BodyId, Bushing, JointKind, Material, Pose, Settings, Shape, Snubber, World};

/// A 0.1 m steel cube (7.85 kg) on a bushing at its centre, hung from a fixed anchor, the bushing's axes turned so that
/// its frame's `x` points along `axis`. Returns the world, the cube, its mass and the frame's turn in the world.
fn cube_on(bushing: Bushing, gravity: DVec3, axis: DVec3, velocity: (DVec3, DVec3)) -> (World, BodyId, f64, DQuat) {
    let mut w = World::new(Settings { gravity, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.1));
    let anchor = w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::IDENTITY)).unwrap();
    let at = DVec3::new(0.0, -0.3, 0.0);
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
    (desc.velocity, desc.angular_velocity) = velocity;
    let cube = w.add_body(&desc).unwrap();
    w.ignore_contacts(anchor, cube);
    let joint = joint_here(&w, JointKind::Bushing(bushing), anchor, cube, at, axis);
    w.add_joint(anchor, cube, &joint).unwrap();
    let mass = Material::STEEL.density.value() * shape.volume().value();
    (w, cube, mass, DQuat::from_rotation_arc(DVec3::X, axis.normalize()))
}

/// A bushing with these stiffnesses and dampings on each axis, and no snubber.
fn bushing(linear: [f64; 3], linear_damping: f64, angular: [f64; 3], angular_damping: f64) -> Bushing {
    Bushing {
        linear: linear.map(NewtonsPerMeter::new),
        linear_damping: [NewtonSecondsPerMeter::new(linear_damping); 3],
        angular: angular.map(NewtonMetersPerRadian::new),
        angular_damping: [NewtonMeterSecondsPerRadian::new(angular_damping); 3],
        snubber: Snubber::default(),
    }
}

/// The cube on a bushing 2, 5 and 10 kN/m stiff along its three (turned) axes, each axis damped critically
/// (`c = 2 √(k m)`), settles where each axis's spring holds its share of the weight: `x_i = m (g · e_i) / k_i` along
/// axis `e_i`, within 0.1 % of the largest. It falls asleep once still (`rest.rs`), about 1 µm short; damped at one
/// 300 N·s/m on every axis, the softest axis crept in overdamped and slept 76 µm (0.34 %) short. Gravity acts at the
/// bushing, so the cube does not turn.
#[test]
fn a_cube_on_a_bushing_sags_its_weight_over_each_axis_stiffness() {
    let k = [2e3, 5e3, 1e4];
    let g = DVec3::new(0.0, -9.806_65, 0.0);
    let start = DVec3::new(0.0, -0.3, 0.0);
    let mut b = bushing(k, 0.0, [1e3; 3], 10.0);
    let mass = Material::STEEL.density.value() * 1e-3;
    b.linear_damping = k.map(|kk| NewtonSecondsPerMeter::new(2.0 * (kk * mass).sqrt()));
    let (mut w, cube, mass, frame) = cube_on(b, g, DVec3::new(1.0, 1.0, 1.0), (DVec3::ZERO, DVec3::ZERO));
    for _ in 0..720 {
        w.step();
    }
    let sag = w.pose(cube).unwrap().position - start;
    let axes = [frame * DVec3::X, frame * DVec3::Y, frame * DVec3::Z];
    let largest = axes.iter().zip(k).map(|(e, kk)| (mass * g.dot(*e) / kk).abs()).fold(0.0, f64::max);
    for (e, kk) in axes.iter().zip(k) {
        let (want, got) = (mass * g.dot(*e) / kk, sag.dot(*e));
        assert!((got - want).abs() <= 1e-3 * largest, "along {e}: sag {got:.6e} m, hand {want:.6e} m");
    }
    let turn = w.pose(cube).unwrap().rotation.angle_between(DQuat::IDENTITY);
    assert!(turn < 1e-9, "the cube turned {turn:.3e} rad");
}

/// Times the swings of `along(world)` over 3 s: the mean period between its upward zero crossings (linear
/// interpolation between steps).
fn period(w: &mut World, along: impl Fn(&World) -> f64) -> f64 {
    let h = 1.0 / 240.0;
    let (mut was, mut crossings) = (along(w), Vec::new());
    for step in 1..=720_u32 {
        w.step();
        let now = along(w);
        if was < 0.0 && now >= 0.0 {
            crossings.push(h * (f64::from(step) - now / (now - was)));
        }
        was = now;
    }
    let (Some(first), Some(last)) = (crossings.first(), crossings.last()) else { return f64::NAN };
    let swings = u32::try_from(crossings.len() - 1).unwrap();
    (last - first) / f64::from(swings)
}

/// Undamped, without gravity, the cube started at 0.2 m/s along the bushing's 2 kN/m axis swings at `ω = √(k / m)`
/// (16 rad/s), its period within 0.3 %, and keeps `½ m v² + ½ k x²` within 1 % of its start. Its 10 N·m/rad turn
/// spring, the cube turning about the same axis at 0.5 rad/s, rings at `√(k / I)` with `I = m s² / 6` (27.6 rad/s).
/// The step's trapezoidal error, `ω h / 2` to the third over three, is below 0.12 % for both.
#[test]
fn a_cube_on_a_bushing_rings_at_its_axis_frequency() {
    let axis = DVec3::new(0.3, 1.0, -0.2).normalize();
    let (k, kr, v) = (2e3, 10.0, 0.2);
    let (mut w, cube, mass, frame) =
        cube_on(bushing([k, 5e3, 1e4], 0.0, [kr, 30.0, 50.0], 0.0), DVec3::ZERO, axis, (axis * v, axis * 0.5));
    let e = frame * DVec3::X;
    let start = DVec3::new(0.0, -0.3, 0.0);
    let first = 0.5 * mass * v * v;
    let along = |w: &World| (w.pose(cube).unwrap().position - start).dot(e);
    let got = period(&mut w, |w| {
        let x = along(w);
        let vx = w.velocity(cube).unwrap().0.dot(e);
        let energy = 0.5 * mass * vx * vx + 0.5 * k * x * x;
        assert!((energy / first - 1.0).abs() < 0.01, "energy {energy:.4e} J of {first:.4e} J");
        x
    });
    let want = std::f64::consts::TAU / (k / mass).sqrt();
    assert!((got / want - 1.0).abs() < 3e-3, "period {got:.5} s, hand {want:.5} s");
    let inertia = mass * 0.1 * 0.1 / 6.0;
    let turned = period(&mut w, |w| {
        let r = w.pose(cube).unwrap().rotation;
        kn_math::rotation_vector(r).dot(e)
    });
    let want = std::f64::consts::TAU / (kr / inertia).sqrt();
    assert!((turned / want - 1.0).abs() < 3e-3, "turn period {turned:.5} s, hand {want:.5} s");
}

/// Two free cubes on an undamped bushing, without gravity, thrown apart and spinning: the bushing is internal, so
/// their linear momentum stays at its start, and their kinetic energy never passes its start (the springs start at
/// rest) by more than 2 %. The free motion's fourth-order Runge-Kutta step keeps it only to its truncation error, which
/// goes as `h⁵` a step: the first step moves 7.6e-9 of it at 240 Hz, 2.4e-10 at 480 Hz and 7.5e-12 at 960 Hz (a ball
/// with a 300 N·m/rad spring between the same cubes, 2.7e-5 at 240 Hz: stiff springs are the step's to resolve). Over
/// 2 s it stays within 1e-5 (3.2e-6 measured); that the springs' forces are internal at each
/// stage is checked exactly in `kn-articulation` (`slide/tests.rs`).
#[test]
fn a_bushing_between_free_bodies_keeps_their_momentum() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.1));
    let mut a = BodyDesc::dynamic(shape, Material::STEEL, Pose::IDENTITY);
    (a.velocity, a.angular_velocity) = (DVec3::new(1.0, 0.2, 0.0), DVec3::new(0.0, 2.0, 1.0));
    let mut b = BodyDesc::dynamic(shape, Material::ALUMINIUM, Pose::at(DVec3::new(0.25, 0.0, 0.0)));
    (b.velocity, b.angular_velocity) = (DVec3::new(-0.5, 0.3, 0.2), DVec3::new(1.0, 0.0, -1.5));
    let (ia, ib) = (w.add_body(&a).unwrap(), w.add_body(&b).unwrap());
    w.ignore_contacts(ia, ib);
    let joint = joint_here(
        &w,
        JointKind::Bushing(bushing([100.0, 150.0, 200.0], 0.0, [0.5, 0.7, 1.0], 0.0)),
        ia,
        ib,
        DVec3::new(0.125, 0.0, 0.0),
        DVec3::new(1.0, 0.5, 0.0),
    );
    w.add_joint(ia, ib, &joint).unwrap();
    let volume = shape.volume().value();
    let (ma, mb) = (Material::STEEL.density.value() * volume, Material::ALUMINIUM.density.value() * volume);
    let inertia = |m: f64| m * 0.1 * 0.1 / 6.0;
    let state = |w: &World| {
        let ((va, wa), (vb, wb)) = (w.velocity(ia).unwrap(), w.velocity(ib).unwrap());
        let p = va * ma + vb * mb;
        let e = 0.5 * (ma * va.length_squared() + mb * vb.length_squared())
            + 0.5 * (inertia(ma) * wa.length_squared() + inertia(mb) * wb.length_squared());
        (p, e)
    };
    let (p0, e0) = state(&w);
    let mut worst: f64 = 0.0;
    for step in 0..480 {
        w.step();
        let (p, e) = state(&w);
        worst = worst.max((p - p0).length() / p0.length());
        assert!((p - p0).length() <= 1e-5 * p0.length(), "step {step}: momentum {p} of {p0}");
        assert!(e <= 1.02 * e0, "step {step}: kinetic energy {e:.4e} J of {e0:.4e} J");
    }
    eprintln!("bushing between free bodies: worst momentum change {worst:.3e}");
}

/// The cube hangs on a 1 kN/m bushing whose snubber takes over 10 mm out, at 100 kN/m more: the soft spring holds
/// 10 N of its 77 N weight by the gap, and the two together the rest, so it settles at
/// `x = gap + (m g − k gap) / (k + k_s)`, 10.66 mm, within 10 µm: it falls asleep about 5 µm short (`rest.rs`).
/// Without the snubber it would hang at 77 mm, and with the snubber but no gap at 0.76 mm.
#[test]
fn a_bushings_snubber_takes_the_load_past_its_gap() {
    let (k, ks, gap) = (1e3, 1e5, 0.01);
    let mut b = bushing([k; 3], 200.0, [1e3; 3], 10.0);
    b.snubber.travel = [Meters::new(gap); 3];
    b.snubber.linear = [NewtonsPerMeter::new(ks); 3];
    let g = 9.806_65;
    let (mut w, cube, mass, _) = cube_on(b, DVec3::new(0.0, -g, 0.0), DVec3::X, (DVec3::ZERO, DVec3::ZERO));
    for _ in 0..1440 {
        w.step();
    }
    let sag = -(w.pose(cube).unwrap().position.y + 0.3);
    let want = gap + (mass * g - k * gap) / (k + ks);
    assert!((sag - want).abs() < 1e-5, "sag {sag:.6e} m, hand {want:.6e} m");
}

/// A world with a bushing, saved partway and restored, goes on as the one it was saved from, to the bit: the slide's
/// rates and its step's state are part of the save (decisions §124).
#[test]
fn a_world_with_a_bushing_restores_bit_for_bit() {
    let mut b = bushing([2e3, 5e3, 1e4], 40.0, [100.0, 200.0, 300.0], 1.0);
    b.snubber.travel = [Meters::new(0.005); 3];
    b.snubber.linear = [NewtonsPerMeter::new(5e4); 3];
    let g = DVec3::new(0.0, -9.806_65, 0.0);
    let (mut w, cube, _, _) =
        cube_on(b, g, DVec3::new(0.2, 1.0, 0.4), (DVec3::new(0.3, 0.1, -0.2), DVec3::new(1.0, -0.5, 2.0)));
    for _ in 0..60 {
        w.step();
    }
    let mut back = World::restore(&w.save().unwrap()).unwrap();
    for step in 0..120 {
        w.step();
        back.step();
        let (a, b) = (w.pose(cube).unwrap(), back.pose(cube).unwrap());
        assert!(a.position.to_array() == b.position.to_array(), "step {step}: {a:?} and {b:?}");
        assert!(a.rotation.to_array() == b.rotation.to_array(), "step {step}: {a:?} and {b:?}");
        assert!(w.velocity(cube) == back.velocity(cube), "step {step}");
    }
}

/// A tonne of steel thrown at 2 cm/s to 1 m/s between an undamped bushing's snubbers of 3 to 100 MN/m, 4 mm either
/// way, knocks for 2 s and never moves faster than it was thrown, within 0.1 %. Before its steps ended where a snubber
/// is met (`kn-articulation`, `meeting.rs`) it took up to 18 % more energy than it had.
#[test]
fn a_bushings_snubbers_give_no_energy() {
    for ks in [3e6, 1e7, 3e7, 1e8] {
        let mut b = bushing([1e5; 3], 0.0, [1e5; 3], 0.0);
        b.snubber.travel = [Meters::new(4e-3); 3];
        b.snubber.linear = [NewtonsPerMeter::new(ks); 3];
        for v in [0.02, 0.05, 0.11, 0.23, 0.4, 0.62, 1.0] {
            let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
            let small = Shape::cuboid(DVec3::splat(0.1));
            let anchor = w.add_body(&BodyDesc::fixed(small, Material::STEEL, Pose::at(DVec3::Y * 3.0))).unwrap();
            let shape = Shape::cuboid(DVec3::new(0.8, 0.4, 0.4));
            let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::IDENTITY);
            desc.velocity = DVec3::Y * v;
            let block = w.add_body(&desc).unwrap();
            let joint = joint_here(&w, JointKind::Bushing(b), anchor, block, DVec3::ZERO, DVec3::X);
            w.add_joint(anchor, block, &joint).unwrap();
            for _ in 0..480 {
                w.step();
                let now = w.velocity(block).unwrap().0.length_squared() / (v * v);
                assert!(now < 1.001, "{ks:.0e} N/m, thrown at {v} m/s: {now:.4} of its energy");
            }
        }
    }
}

/// A cube spun half a radian out on an undamped bushing five times as stiff about one axis as about another,
/// keeps its energy through 60 s of turning over and over: the springs' moment is what their energy falls by, whichever way
/// round it goes. With the springs' parts taken for the moment itself it took up or lost some of it at every round.
#[test]
fn a_bushing_stiffer_about_one_axis_gives_a_turning_body_no_energy() {
    let k = [0.5, 1.2, 2.5];
    for way in [1.0, -1.0] {
        let spin = DVec3::new(1.5, 5.0 * way, 3.0);
        let still = DVec3::ZERO;
        let (mut w, cube, mass, _) = cube_on(bushing([1e4; 3], 0.0, k, 0.0), still, DVec3::X, (still, spin));
        let inertia = mass * 0.1 * 0.1 / 6.0;
        let energy = |w: &World| {
            let turn = kn_math::rotation_vector(w.pose(cube).unwrap().rotation);
            let (v, spin) = w.velocity(cube).unwrap();
            let held = (turn * turn).dot(DVec3::from_array(k));
            0.5 * (mass * v.length_squared() + inertia * spin.length_squared() + held)
        };
        let first = energy(&w);
        let (mut least, mut most) = (first, first);
        for _ in 0..3600 {
            w.step();
            let now = energy(&w);
            (least, most) = (least.min(now), most.max(now));
        }
        println!("way {way}: {first} J, {least} to {most}");
        assert!(least > 0.97 * first && most < 1.03 * first, "way {way}: {first} J went from {least} to {most} J");
    }
}
