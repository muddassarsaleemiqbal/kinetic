//! A blade's blow by hand: a ball batted away, and a blade broken on a post, with the momentum kept.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{Joules, KilogramsPerCubicMeter, Meters};

use super::super::tests::{helicopter, rate};
use super::super::{RotorMount, Strike};

/// The rotor's speed, rad/s.
const SPIN: f64 = 50.0;

/// The light helicopter's rotor turning in no gravity, and a body of `shape`, `mass` kg, `reach` m to starboard of the
/// hub at its height, a quarter turn from either blade.
fn beside(shape: Shape, mass: f64, reach: f64) -> (World, RotorMount, BodyId) {
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let (mut w, mount, _) = helicopter(settings, DVec3::ZERO, SPIN);
    let density = KilogramsPerCubicMeter::new(mass / shape.volume().value());
    let desc = BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, Pose::at(DVec3::new(reach, 1.0, 0.0)));
    let id = w.add_body(&desc).unwrap();
    (w, mount, id)
}

/// Turns the rotor until a blade strikes, at most half a turn on, and takes that step.
fn until(w: &mut World, mount: &mut RotorMount, through: f64) -> Strike {
    for _ in 0..16 {
        let struck = mount.strike(w, Joules::new(through), None, &[]);
        w.step();
        if let Some(first) = struck.first() {
            return *first;
        }
    }
    unreachable!("a blade passes every half turn")
}

/// The whole world's momentum and its angular momentum about the mast's axis.
fn momentum(w: &World) -> (DVec3, f64) {
    w.bodies().fold((DVec3::ZERO, 0.0), |(sum, about), id| {
        let Some(mass) = w.mass(id) else { return (sum, about) };
        let ((v, turn), pose) = (w.velocity(id).unwrap(), w.pose(id).unwrap());
        let push = v * mass.mass.value();
        let own = pose.rotation.inverse() * turn;
        let spin = pose.rotation * (own * DVec3::from_array(mass.inertia.map(|i| i.value())));
        (sum + push, about + (pose.position.cross(push) + spin).y)
    })
}

/// A 0.5 kg ball 2 m out, met by a blade that shows `I / r²` = 8.7 kg there, leaves at `V / (1 + m r² / I)`, the
/// blade's speed there but for the 5 % it costs it, along the way the blade goes; the blade holds, and the rotor loses
/// the ball's `m v r`.
#[test]
fn a_ball_is_batted_away() {
    let (mut w, mut mount, ball) = beside(Shape::Sphere { radius: Meters::new(0.03) }, 0.5, 2.0);
    let before = momentum(&w);
    let struck = until(&mut w, &mut mount, 1.0e9);
    assert!(struck.body == Some(ball) && struck.thrown.is_none() && !mount.state.is_broken());
    let speed = SPIN * 2.0 / (1.0 + 0.5 * 4.0 / mount.rotor.inertia.value());
    let v = w.velocity(ball).unwrap().0;
    assert!((v.length() - speed).abs() < 0.03 * speed && v.z.abs() > 0.99 * v.length(), "{v} against {speed}");
    let after = momentum(&w);
    assert!((after.0 - before.0).length() < 1e-6 * speed && (after.1 - before.1).abs() < 1e-4 * before.1, "{after:?}");
}

/// A 60 kg post 2 cm thick and 20 m tall, 3 m out, breaks a blade that 2 kJ bends through: it parts half a chord inside the post,
/// what is beyond flies off at its middle's `Ω r`, and the blow is the one that spends 2 kJ. With the thrown piece put
/// in the world the momentum is what it was, and the stub turns past the post.
#[test]
fn a_blade_breaks_on_a_post() {
    let post = Shape::cuboid(DVec3::new(0.02, 20.0, 0.02));
    let (mut w, mut mount, id) = beside(post, 60.0, 3.0);
    let before = momentum(&w);
    let struck = until(&mut w, &mut mount, 2.0e3);
    let (radius, chord) = (mount.rotor.blade.radius.value(), mount.rotor.blade.chord.value());
    let (piece, left) = (struck.thrown.unwrap(), mount.state.left(struck.blade));
    assert!(struck.body == Some(id) && (left * radius - (3.0 - 0.5 * chord)).abs() < 0.015, "{left}");
    let middle = 0.5 * (1.0 + left) * radius;
    assert!((piece.velocity.0.length() - SPIN * middle).abs() < 1e-3 * SPIN * middle, "{piece:?}");
    let mass = 1.0 / (9.0 / mount.rotor.inertia.value() + 1.0 / 60.0);
    let speed = SPIN * 3.0;
    let blow = mass * (speed - (speed * speed - 2.0 * 2.0e3 / mass).sqrt());
    assert!((struck.energy.value() - 2.0e3).abs() < 1e-6 && (struck.impulse.length() - blow).abs() < 0.01 * blow);
    w.add_body(&piece.body(Material::ALUMINIUM)).unwrap();
    // The leaf's share of what the lost length did is its spin's alone: the other blade's pull on the hub is
    // `RotorMount::load`'s.
    let after = momentum(&w);
    let off = piece.velocity.0 * piece.mass.mass.value();
    assert!((after.0 - before.0 - off).length() < 1e-6 * off.length(), "{after:?}");
    assert!((after.1 - before.1).abs() < 0.01 * before.1, "{after:?} against {before:?}");
    assert!(rate(&w, mount.shaft) > 0.9 * SPIN);
    for _ in 0..8 {
        let next = mount.strike(&mut w, Joules::new(2.0e3), None, &[]);
        assert!(next.iter().all(|s| s.blade != struck.blade), "{next:?}");
        w.step();
    }
}
