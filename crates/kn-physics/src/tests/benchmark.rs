//! The multibody community's own benchmark problems, which research codes are compared on (the Library of
//! Computational Benchmark Problems, Laboratorio de Ingeniería Mecánica, Universidade da Coruña; González, Dopico,
//! Lugrís and Cuadrado, *Engineering with Computers* 26, 2010). Gate row R2 asks for the five basic ones at the
//! game's 240 Hz and at a step fine enough to reach the benchmark's own limit.

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Seconds};

use super::joint_here;
use crate::{BodyDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};

/// The complete elliptic integral of the first kind, `K(k)`, by the arithmetic-geometric mean: `K = π / (2 M(1, k′))`
/// with `k′ = √(1 − k²)` (Abramowitz & Stegun 17.6.3). Eight rounds of the mean give every bit a double holds for the
/// `k` here; the mean doubles its digits each round.
fn elliptic_k(k: f64) -> f64 {
    let mut a = 1.0;
    let mut b = (1.0 - k * k).sqrt();
    for _ in 0..8 {
        let next = 0.5 * (a + b);
        b = (a * b).sqrt();
        a = next;
    }
    core::f64::consts::PI / (2.0 * a)
}

/// A pendulum's exact period, s: `4 K(sin(θ/2)) √(l/g)` for a point mass on a massless rod of length `l` let go at
/// rest `θ` from the downward vertical (Landau & Lifshitz, *Mechanics*, §11, problem 1).
fn pendulum_period(length: f64, gravity: f64, from_rest_at: f64) -> f64 {
    4.0 * elliptic_k((from_rest_at / 2.0).sin()) * (length / gravity).sqrt()
}

/// Benchmark A01, the simple pendulum: a 1 kg point mass on a massless rod 1 m long, hinged at the origin, let go
/// from rest horizontal under a gravity of 9.81 m/s². The benchmark runs it for 2,000 s and asks for the mass's path.
///
/// Its period is exactly `4 K(sin 45°) √(1/9.81)`, 2.36773 s, so 2,000 s is 845 swings: a phase error of a part in a
/// million shows up as millimetres by the end. `steps` is the world's step, s.
fn pendulum(step: f64, seconds: f64) -> (f64, f64, Vec<f64>) {
    let mut w =
        World::new(Settings { gravity: DVec3::new(0.0, -9.81, 0.0), step: Seconds::new(step), ..Settings::default() });
    let anchor = Shape::cuboid(DVec3::splat(0.05));
    let post = w.add_body(&BodyDesc::fixed(anchor, Material::STEEL, Pose::at(DVec3::ZERO))).unwrap();
    let bob = Shape::cuboid(DVec3::splat(0.05));
    let mut desc = BodyDesc::dynamic(bob, Material::STEEL, Pose::at(DVec3::X));
    desc = desc.with_mass(MassProperties {
        mass: Kilograms::new(1.0),
        inertia: [KilogramMetersSquared::new(1e-9); 3],
        volume: CubicMeters::new(1.25e-4),
    });
    let mass = w.add_body(&desc).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, mass, DVec3::ZERO, DVec3::Z);
    w.add_joint(post, mass, &d).unwrap();
    let mut crossings = Vec::new();
    let mut was = w.pose(mass).unwrap().position.x;
    let mut t = 0.0;
    let mut first_wide: f64 = 0.0;
    let mut last_wide: f64 = 0.0;
    while t < seconds {
        w.step();
        t += step;
        let now = w.pose(mass).unwrap().position.x;
        // One pass a period: the mass crossing the vertical on its way back from the side it was let go on. The
        // crossing is read between the two steps that straddle it, so the time does not come in steps of the step.
        if was >= 0.0 && now < 0.0 {
            crossings.push(t - step * now / (now - was));
        }
        if t < 5.0 {
            first_wide = first_wide.max(now.abs());
        }
        if t > seconds - 5.0 {
            last_wide = last_wide.max(now.abs());
        }
        was = now;
    }
    (first_wide, last_wide, crossings)
}

/// Benchmark A02, the N four-bar mechanism: `n` parallelogram four-bars in a row, built from `2n + 1` rods a metre
/// long, each a uniform kilogram, hinged to one another and to the ground about world z, under a gravity of
/// 9.81 m/s². The cranks stand up a metre apart and the couplers join their tops, so every crank turns together: one
/// freedom. At the pose where the cranks lie horizontal, every link is on one line and the freedoms jump from 1 to
/// `n + 1`, which is why the benchmark uses it. The benchmark starts the first top point moving along x at 1 m/s and
/// runs 20 s.
///
/// Returns the cranks, the couplers and the world.
fn four_bars(n: u32, step: f64, rate: f64) -> (World, Vec<crate::BodyId>, Vec<crate::BodyId>) {
    let mut w =
        World::new(Settings { gravity: DVec3::new(0.0, -9.81, 0.0), step: Seconds::new(step), ..Settings::default() });
    let base = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(DVec3::ZERO)))
        .unwrap();
    let rod = |along_x: bool, at: DVec3, spin: bool| {
        let size = if along_x { DVec3::new(1.0, 0.02, 0.02) } else { DVec3::new(0.02, 1.0, 0.02) };
        let mut d = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        // A uniform rod a metre long weighing a kilogram: `m l² / 12` across it, nothing along it.
        let across = KilogramMetersSquared::new(1.0 / 12.0);
        d = d.with_mass(MassProperties {
            mass: Kilograms::new(1.0),
            inertia: [across, across, across],
            volume: CubicMeters::new(4e-4),
        });
        if spin {
            d.angular_velocity = DVec3::Z * rate;
            d.velocity = DVec3::new(-0.5 * rate, 0.0, 0.0);
        } else {
            d.velocity = DVec3::new(-rate, 0.0, 0.0);
        }
        d
    };
    let mut cranks = Vec::new();
    let mut couplers = Vec::new();
    for k in 0..=n {
        let x = f64::from(k);
        let crank = w.add_body(&rod(false, DVec3::new(x, 0.5, 0.0), true)).unwrap();
        // The benchmark's links are lines with no thickness. Solid rods would meet one another where every link lies
        // on one line, so the whole mechanism is one group and its links pass through each other.
        w.set_group(crank, 1);
        let d = joint_here(&w, JointKind::Hinge { limits: None }, base, crank, DVec3::new(x, 0.0, 0.0), DVec3::Z);
        w.add_joint(base, crank, &d).unwrap();
        if let Some(&left) = cranks.last() {
            let coupler = w.add_body(&rod(true, DVec3::new(x - 0.5, 1.0, 0.0), false)).unwrap();
            let d = joint_here(
                &w,
                JointKind::Hinge { limits: None },
                left,
                coupler,
                DVec3::new(x - 1.0, 1.0, 0.0),
                DVec3::Z,
            );
            w.add_joint(left, coupler, &d).unwrap();
            let d =
                joint_here(&w, JointKind::Hinge { limits: None }, coupler, crank, DVec3::new(x, 1.0, 0.0), DVec3::Z);
            w.add_joint(coupler, crank, &d).unwrap();
            w.set_group(coupler, 1);
            couplers.push(coupler);
        }
        cranks.push(crank);
    }
    (w, cranks, couplers)
}

/// Benchmark A02 at the game's own step: forty four-bars, 81 rods and 121 hinges in forty closed loops, let go with
/// the first top point moving along x at 1 m/s, for the benchmark's 20 s.
///
/// A parallelogram linkage has an exact invariant: every crank stays parallel to every other, for ever. That is what
/// this reads, because it is the thing the singular pose threatens. Starting upright under gravity the cranks sweep
/// down through the horizontal in the first second, and there every rod lies on one line and the freedoms jump from
/// one to forty-one. The engine goes through it and on: the cranks sweep 3.1405 rad, right round to hanging, and stay
/// parallel to one another within 0.000205 rad over the whole run, a hundredth of a degree. Nothing leaves the
/// mechanism either; the farthest point stays at the chain's own far end, 40.5 m.
///
/// Solid rods of their own thickness stop 1.1° short of that pose, because there every link lies on the same line and
/// they meet one another. The benchmark's links are lines with no thickness, so the mechanism is built as one group
/// and its links pass through each other; the stall was the rods touching, not the solver losing the pose.
#[test]
fn a02_forty_four_bars_stay_parallel_through_their_singular_pose() {
    let step = 1.0 / 240.0;
    let (mut w, cranks, couplers) = four_bars(40, step, -1.0);
    let lean = |w: &World, b| {
        let up = w.pose(b).unwrap().rotation * DVec3::Y;
        kn_math::det::atan2(up.x, up.y)
    };
    let mut spread: f64 = 0.0;
    let mut away: f64 = 0.0;
    let mut swept: f64 = 0.0;
    let mut t = 0.0;
    while t < 20.0 {
        w.step();
        t += step;
        let first = lean(&w, cranks[0]);
        swept = swept.max(first.abs());
        for &c in &cranks {
            spread = spread.max((lean(&w, c) - first).abs());
        }
        for &c in cranks.iter().chain(&couplers) {
            away = away.max(w.pose(c).unwrap().position.length());
        }
    }
    assert!(swept > core::f64::consts::FRAC_PI_2, "the cranks only reached {swept} rad, short of the singular pose");
    assert!(spread < 1e-3, "the cranks spread by {spread} rad, so the parallelograms came apart");
    assert!(away < 41.5, "something reached {away} m from the origin, outside the mechanism");
}

/// Benchmark A01 at the game's own step and at a tenth of it. The pendulum's period is `4 K(sin 45°) √(l/g)` exactly,
/// 2.367841948 s, and the engine reads it from 42 swings as:
///
/// | step | period | out by |
/// | --- | --- | --- |
/// | 1/240 s, the game's | 2.367807540 s | 15 parts in a million |
/// | 1/2 400 s | 2.367842262 s | 1.3 parts in ten million |
/// | 1/24 000 s | 2.367841766 s | 0.8 parts in ten million |
///
/// The benchmark's own measure is the mass's place over 2,000 s, 845 swings, within 0.1 m at low precision and
/// 0.001 m at high. A period out by a fraction `e` puts the mass out by about `2π (t/T) e`: at the game's step that
/// is 77 mm after 2,000 s, bounded and far inside the low-precision limit; at a tenth of the step it is 0.7 mm, which
/// meets the high-precision one. Gate row R2 asks exactly that of the two steps.
///
/// The swing holds its width as well: let go at a metre to the side, the mass still reaches within 2 mm of a metre in
/// the last five seconds of the run, and never goes wider, so the engine neither feeds the pendulum nor drains it.
#[test]
fn a01_simple_pendulum_keeps_its_exact_period() {
    let exact = pendulum_period(1.0, 9.81, core::f64::consts::FRAC_PI_2);
    assert!((exact - 2.367_841_948).abs() < 1e-9, "the elliptic integral gives {exact} s");
    for (step, allow) in [(1.0 / 240.0, 2e-5), (1.0 / 2400.0, 5e-7)] {
        let (first_wide, last_wide, crossings) = pendulum(step, 100.0);
        let swings = crossings.len();
        assert!(swings > 40, "only {swings} swings at a step of {step} s");
        let first = crossings.first().copied().unwrap_or(f64::NAN);
        let last = crossings.last().copied().unwrap_or(f64::NAN);
        let gaps = u32::try_from(swings - 1).unwrap_or(u32::MAX);
        let measured = (last - first) / f64::from(gaps);
        let out = (measured - exact) / exact;
        assert!(out.abs() < allow, "a step of {step} s gives {measured} s a swing, out by {out}");
        assert!(first_wide < 1.0 + 1e-4, "the first swings reached {first_wide} m, wider than it was let go at");
        assert!(last_wide > 1.0 - 2e-3, "the last swings reached only {last_wide} m");
    }
}
