//! A craft's loads worked out once for several steps ([`Notebook::for_steps`], [`crate::Held`]).

use kn_math::DVec3;

use crate::{BodyDesc, BodyId, Burden, Material, Notebook, Pose, Settings, Shape, World};

/// How stiff the water is to a boat, N/m a kg: it bobs at 3 rad/s.
const STIFF: f64 = 9.0;

fn floating() -> (World, BodyId, f64) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let boat = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::STEEL, Pose::at(DVec3::Y));
    let boat = w.add_body(&boat).unwrap();
    let mass = w.mass(boat).unwrap().mass.value();
    (w, boat, mass)
}

/// Pushes the boat back to the level it floats at.
fn bob(on: &mut impl Burden, boat: BodyId, mass: f64) {
    let at = on.pose(boat).unwrap().position;
    on.apply_force(boat, DVec3::NEG_Y * STIFF * mass * at.y, at);
}

/// How high a boat that bobs a metre bobs after twenty seconds, its push worked out every `steps` steps.
fn after_twenty_seconds(steps: u32) -> f64 {
    let (mut w, boat, mass) = floating();
    let mut high = 0.0_f64;
    for _ in 0..20 * 240 / steps {
        let mut book = Notebook::for_steps(&w, steps);
        assert!((book.settings().step.value() - f64::from(steps) / 240.0).abs() < 1e-12);
        bob(&mut book, boat, mass);
        let (rest, held) = book.hold();
        w.take(rest);
        for _ in 0..steps {
            held.again(&mut w);
            w.step();
        }
        let (at, v) = (w.pose(boat).unwrap().position.y, w.velocity(boat).unwrap().0.y);
        high = at.hypot(v / STIFF.sqrt());
    }
    high
}

/// A push held for four steps, read where the boat will be in their middle, feeds its bobbing no more than one worked out at each step. By hand that
/// one comes half a step late, 1/480 s, and feeds it by `exp(ω² t / 960)`, 1.206 times in twenty seconds; one read at the start of four steps
/// would come two steps late and feed it 2.12 times.
#[test]
fn a_push_held_for_four_steps_feeds_no_more_than_one_at_each() {
    let (each, held) = (after_twenty_seconds(1), after_twenty_seconds(4));
    println!("{each:.4} m by a push at each step, {held:.4} m by one held for four");
    let hand = (STIFF * 20.0 / 960.0).exp();
    assert!((each / hand - 1.0).abs() < 0.005 && (held / each - 1.0).abs() < 0.005, "{each} {held} {hand}");
}

/// Held for one step, everything is as in a plain notebook, to the bit.
#[test]
fn held_for_one_step_it_is_as_ever() {
    let (mut a, boat, mass) = floating();
    let (mut b, ..) = floating();
    for _ in 0..240 {
        let mut book = Notebook::for_steps(&a, 1);
        bob(&mut book, boat, mass);
        let (rest, held) = book.hold();
        a.take(rest);
        held.again(&mut a);
        bob(&mut b, boat, mass);
        a.step();
        b.step();
    }
    assert_eq!(
        a.pose(boat).unwrap().position.to_array().map(f64::to_bits),
        b.pose(boat).unwrap().position.to_array().map(f64::to_bits)
    );
}
