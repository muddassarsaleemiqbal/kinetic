//! A ball joint swung until it lets go.

use kn_math::DVec3;
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::Newtons;
use kn_wear::BallStud;

use crate::WornStud;

/// A 500 kg lump hangs from a ball joint and swings a full radian: a new stud, which 25 kN pulls out, holds it for good; run
/// dry and hard it wears by Archard's law, knocks once its play has doubled, and lets the lump go when its lip holds less
/// than the swing pulls, at most three times its weight.
#[test]
fn a_worn_ball_joint_knocks_and_then_lets_its_stud_go() {
    let mut w = World::default();
    let post = Shape::cuboid(DVec3::splat(0.1));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::IDENTITY)).unwrap();
    let side = libm::cbrt(500.0 / 7_850.0);
    let at = DVec3::new(libm::sin(1.0), -libm::cos(1.0), 0.0);
    let lump = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), Material::STEEL, Pose::at(at));
    let lump = w.add_body(&lump).unwrap();
    let ball = w.add_joint(post, lump, &JointDesc::new(JointKind::Ball, DVec3::ZERO, -at, DVec3::X)).unwrap();
    // The rod hangs along its own line: that is the way out, up it, as the load holds the lump.
    let mut stud = WornStud::new(ball, BallStud::car(), -at);
    for _ in 0..240 * 5 {
        w.step();
        assert!(!stud.step(&mut w));
    }
    assert!(stud.play().value() == 0.0 && stud.stud.holds().value() > 0.999 * 25e3);
    (stud.stud.bush.grease, stud.stud.bush.wear) = (0.0, 5e-12);
    let (mut knocks, mut parted) = (None, None);
    for n in 0..240 * 60 {
        w.step();
        if stud.step(&mut w) {
            parted = Some(n);
            break;
        }
        if knocks.is_none() && w.is_loop(ball) {
            knocks = Some(n);
        }
    }
    println!("knocks at {knocks:?}, parted at {parted:?}, held {:.0} N", stud.stud.holds().value());
    let weight = Newtons::new(500.0 * 9.806_65);
    let held = stud.stud.holds().value() / weight.value();
    assert!(knocks.unwrap() < parted.unwrap() && (0.0..3.0).contains(&held) && w.faults() == 0);
    let last = w.pose(lump).unwrap().position.y;
    (0..240).for_each(|_| w.step());
    assert!(w.pose(lump).unwrap().position.y < last - 3.0, "it falls");
}
