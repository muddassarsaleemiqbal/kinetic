//! A car on something that moves (`crate::Decks`).

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::{NewtonMeters, Radians};

use super::car::{Car, MASS, sedan_at};
use crate::{Decks, Plane, Tread};

/// A steel deck 60 m long, its top at the ground's height, free to run along `x` on a rail.
fn barge(w: &mut World) -> (BodyId, f64) {
    let shape = Shape::cuboid(DVec3::new(60.0, 0.05, 6.0));
    let deck = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * -0.025))).unwrap();
    let post = Shape::cuboid(DVec3::splat(0.2));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::Y * -20.0))).unwrap();
    let rail = JointKind::Slider { limits: None };
    w.add_joint(post, deck, &JointDesc::new(rail, DVec3::Y * 19.975, DVec3::ZERO, DVec3::X)).unwrap();
    (deck, shape.volume().value() * Material::STEEL.density.value())
}

/// A step with the car on `decks` over a road far below.
fn step(car: &mut Car, decks: &Decks) {
    let mut far = Plane::slope(Radians::new(0.0));
    far.road.point = DVec3::Y * -30.0;
    let laid = decks.look(&car.world);
    car.step(&laid.over(&far, Tread::Rubber));
}

/// The car locks its wheels at 5 m/s on a deck that runs free: it slides, drags the deck along and rides on it, the two at
/// the speed their momentum gives them (`m v / (m + M)`), the momentum along the rail kept to rounding all the way, and
/// the deck carrying its weight.
#[test]
fn a_car_braked_on_a_free_deck_takes_it_along() {
    let mut car = sedan_at(Radians::new(0.0), 5.0);
    let (deck, heavy) = barge(&mut car.world);
    let mut decks = Decks::default();
    decks.add(deck);
    let along = |car: &Car| {
        let bodies = car.world.export().bodies;
        let of = |(id, b): (BodyId, &kn_physics::BodyExport)| {
            if b.fixed { 0.0 } else { b.mass * car.world.velocity(id).unwrap().0.x }
        };
        car.world.bodies().zip(&bodies).map(of).sum::<f64>()
    };
    let start = along(&car);
    for k in 0..1200 {
        if k == 240 {
            for t in &mut car.tyres {
                t.set_brake(NewtonMeters::new(1e5));
            }
        }
        step(&mut car, &decks);
        assert!((along(&car) - start).abs() < 1e-6 * start, "step {k}: {} from {start}", along(&car));
    }
    let v = |b| car.world.velocity(b).unwrap().0.x;
    let want = start / (MASS + heavy);
    assert!((v(deck) - want).abs() < 1e-3 && (v(car.body) - want).abs() < 1e-2, "{} {} {want}", v(deck), v(car.body));
    let load: f64 = car.tyres.iter().map(|t| t.load().value()).sum();
    assert!((load - MASS * 9.81).abs() < 0.01 * MASS * 9.81, "{load} N");
    assert!(car.tyres.iter().all(|t| t.deck() == Some(deck)));
    // The deck taken away, its rows with it, the car falls and its tyres go on.
    car.world.remove_body(deck);
    decks.remove(deck);
    let from = car.world.pose(car.body).unwrap().position.y;
    for _ in 0..120 {
        step(&mut car, &decks);
    }
    assert!(car.world.pose(car.body).unwrap().position.y < from - 1.0 && car.tyres.iter().all(|t| t.deck().is_none()));
}
