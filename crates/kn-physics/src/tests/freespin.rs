//! A body turning freely, against Euler's equations: the rate its own axes see its spin come round at, and the
//! angular momentum that nothing is there to change.

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Seconds};

use crate::{BodyDesc, MassProperties, Material, Pose, Settings, Shape, World};

/// A free disc 0.5 m across and 0.2 m thick, of 10 kg, spun at `spin` rad/s about its own axis with a hundredth of
/// that across it, in no gravity and touching nothing, stepped `seconds` at `step`: how far the across-axis part of
/// its spin came round in its own axes (rad), how long that took (s), and the largest the angular momentum strayed
/// from its first value, as a fraction of it.
///
/// For a body with two equal moments the across-axis spin comes round in its own axes at exactly
/// `ω (I₃ − I₁) / I₁` (Landau & Lifshitz, *Mechanics*, §36; Goldstein, *Classical Mechanics*, the free symmetric
/// top), and the momentum itself cannot change at all, because nothing acts on the body.
fn free_disc(spin: f64, step: f64, seconds: f64) -> (f64, f64, f64) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, step: Seconds::new(step), ..Settings::default() });
    let (radius, half_length, mass) = (0.25, 0.1, 10.0);
    let along = 0.5 * mass * radius * radius;
    let across = mass * (3.0 * radius * radius + 4.0 * half_length * half_length) / 12.0;
    let shape =
        Shape::Cylinder { half_length: kn_units::Meters::new(half_length), radius: kn_units::Meters::new(radius) };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::ZERO));
    desc = desc.with_mass(MassProperties {
        mass: Kilograms::new(mass),
        inertia: [along, across, across].map(KilogramMetersSquared::new),
        volume: CubicMeters::new(mass / Material::STEEL.density.value()),
    });
    desc.angular_velocity = DVec3::new(spin, spin / 100.0, 0.0);
    let body = w.add_body(&desc).unwrap();
    let moment = |w: &World| {
        let (_, turn) = w.velocity(body).unwrap();
        let q = w.pose(body).unwrap().rotation;
        let own = q.inverse() * turn;
        q * DVec3::new(along * own.x, across * own.y, across * own.z)
    };
    let first = moment(&w);
    let (mut round, mut was, mut t, mut strayed) = (0.0, 0.0, 0.0, 0.0_f64);
    while t < seconds {
        w.step();
        t += step;
        let q = w.pose(body).unwrap().rotation;
        let own = q.inverse() * w.velocity(body).unwrap().1;
        let phase = kn_math::det::atan2(own.z, own.y);
        let mut step_on = phase - was;
        // Unwrapped, so that the turns add up instead of folding into one.
        if step_on > core::f64::consts::PI {
            step_on -= core::f64::consts::TAU;
        } else if step_on < -core::f64::consts::PI {
            step_on += core::f64::consts::TAU;
        }
        if t > step * 1.5 {
            round += step_on;
        }
        was = phase;
        strayed = strayed.max((moment(&w) - first).length() / first.length());
    }
    (round, t, strayed)
}

/// A free disc's spin comes round in its own axes at `ω (I₃ − I₁) / I₁`, and its angular momentum does not move.
///
/// The disc here is 0.5 m across and 0.2 m thick, so `I₃ = 0.3125` and `I₁ = 0.18958` kg·m², and spun at 20 rad/s its
/// across-axis spin comes round at exactly 12.967033 rad/s, 41 turns in twenty seconds. The engine reads 12.964329 at
/// the game's own step, two parts in ten thousand out, and its angular momentum, which nothing is there to change,
/// strays by two parts in ten thousand million of itself over the whole run.
#[test]
fn a_free_discs_spin_comes_round_at_eulers_rate_and_keeps_its_momentum() {
    let (along, across) = (0.3125, 10.0 * (3.0 * 0.0625 + 0.04) / 12.0);
    let spin = 20.0;
    let exact = spin * (along - across) / across;
    let (round, over, strayed) = free_disc(spin, 1.0 / 240.0, 20.0);
    let rate = round / over;
    assert!((rate - exact).abs() < 5e-4 * exact.abs(), "came round at {rate} rad/s, not {exact}");
    assert!(strayed < 1e-5, "its angular momentum strayed by {strayed} of itself");
}

/// A plank thrown end over end turns the same, to the bit, whatever else its world has in it: a pendulum far off, which the
/// general solver steps, or a weight on a rope. With either there it turned as if something held it, its spin kept fixed in
/// space through each step, and in a second it lay a tenth of a radian and more from where it lay by itself.
#[test]
fn a_thrown_plank_turns_the_same_whatever_else_there_is() {
    let away = DVec3::new(50.0, 0.0, 0.0);
    let thrown = |beside: &dyn Fn(&mut World)| {
        let mut w = World::default();
        beside(&mut w);
        let mut desc =
            BodyDesc::dynamic(Shape::cuboid(DVec3::new(2.0, 0.2, 0.04)), Material::STEEL, Pose::at(DVec3::ZERO));
        desc.angular_velocity = DVec3::new(9.0, 6.0, 4.0);
        let plank = w.add_body(&desc).unwrap();
        for _ in 0..240 {
            w.step();
        }
        w.pose(plank).unwrap().rotation
    };
    let ball = |w: &mut World, at: DVec3| {
        let shape = Shape::Sphere { radius: kn_units::Meters::new(0.1) };
        w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at))).unwrap()
    };
    let alone = thrown(&|_| {});
    let pendulum = thrown(&|w| {
        let post = super::rope_limits::fixed(w, away);
        let bob = ball(w, away + DVec3::X);
        w.add_joint(post, bob, &crate::JointDesc::new(crate::JointKind::Ball, DVec3::ZERO, -DVec3::X, DVec3::X))
            .unwrap();
    });
    let hung = thrown(&|w| {
        let post = super::rope_limits::fixed(w, away);
        let bob = ball(w, away - DVec3::Y);
        w.add_rope(&super::rope_damping::straight(post, bob, 0.0)).unwrap();
    });
    assert_eq!(alone, pendulum, "beside a pendulum");
    assert_eq!(alone, hung, "beside a weight on a rope");
}
