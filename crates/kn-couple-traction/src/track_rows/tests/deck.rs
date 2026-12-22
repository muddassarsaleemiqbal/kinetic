//! A crawler on something that moves (`crate::Decks`).

use kn_math::DVec3;
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape};
use kn_units::Radians;

use super::crawler::{MASS, RADIUS, crawler};
use crate::{Decks, Plane, Tread};

/// The crawler walks forward along a pontoon free to run along `x`: the pontoon runs back under it by its share of the
/// momentum, the two together keeping none to rounding, its shoes holding on it at the belt's speed; and when it stops,
/// both stand.
#[test]
fn a_crawler_walking_on_a_pontoon_sets_it_running_back() {
    let mut c = crawler(Radians::new(0.0));
    let shape = Shape::cuboid(DVec3::new(24.0, 0.05, 6.0));
    let heavy = shape.volume().value() * Material::STEEL.density.value();
    let deck = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * -0.025));
    let deck = c.world.add_body(&deck).unwrap();
    let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * -20.0));
    let post = c.world.add_body(&post).unwrap();
    let rail = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Y * 19.975, DVec3::ZERO, DVec3::X);
    c.world.add_joint(post, deck, &rail).unwrap();
    let mut decks = Decks::default();
    decks.add(deck);
    let mut far = Plane::slope(Radians::new(0.0));
    far.road.point = DVec3::Y * -30.0;
    let frame = |c: &super::crawler::Crawler| c.world.velocity(c.frame).unwrap().0.x;
    let raft = |c: &super::crawler::Crawler| c.world.velocity(deck).unwrap().0.x;
    // A forward roll turns the sprocket backward about its axle.
    let speed = 0.8;
    for k in 0..1440 {
        let ramp = (f64::from(k) / 240.0).min(1.0) * f64::from(u8::from(k < 960));
        c.drive([-speed * ramp / RADIUS; 2]);
        let laid = decks.look(&c.world);
        c.step(&laid.over(&far, Tread::Steel));
        let sum = MASS * frame(&c) + heavy * raft(&c);
        assert!(sum.abs() < 1e-3 * MASS * speed, "step {k}: {sum} N s");
        if k == 900 {
            let want = speed * heavy / (MASS + heavy);
            assert!((frame(&c) - want).abs() < 0.01 * speed, "{} against {want}", frame(&c));
        }
    }
    assert!(frame(&c).abs() < 1e-3 && raft(&c).abs() < 1e-3, "{} {}", frame(&c), raft(&c));
    let load: f64 = c.tracks.iter().flat_map(|t| t.loads()).map(|n| n.value()).sum();
    assert!((load - MASS * 9.81).abs() < 0.01 * MASS * 9.81, "{load} N");
}
