//! Welds break one at a time, the worst first (`docs/research/prevalidate-damage-wear.md` §3.2).

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// A chain of 10 steel bars (0.2 m long, 50 mm square) welded end to end from a wall, each weld 30 mm square, in no
/// gravity, its tip pushed sideways for one step with 1.4 kN, about 1.5 times its root weld's ultimate moment
/// (`M = σ_u b³ / 6`, 1.8 kN·m at 400 MPa, over 2 m). Its welds break one at a time, the worst first, then the loads are
/// solved again: one real break leaves the rest of the chain free, its welds unloaded. Breaking every weld past
/// ultimate at once kept the load on welds whose load path the first break had cut: in the pre-validation's spike, at
/// 1.5 times, 4 welds and 5 bodies (decisions §20's 1,005 welds into 857 pieces).
#[test]
fn one_real_break_breaks_one_weld() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let wall = Shape::cuboid(DVec3::splat(0.4));
    let wall = w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 2.0, 0.0)))).unwrap();
    let (n, l, b, weld) = (10_u32, 0.2, 0.05, 0.03);
    let member = Member {
        section: Section::Rectangle { y: Meters::new(weld), z: Meters::new(weld) },
        material: Material::STEEL,
    };
    let mut prev = wall;
    let mut prev_end = DVec3::new(0.2, 0.0, 0.0);
    let mut joints = Vec::new();
    for k in 0..n {
        let centre = DVec3::new(l * (f64::from(k) + 0.5), 2.0, 0.0);
        let bar = w
            .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(l, b, b)), Material::STEEL, Pose::at(centre)))
            .unwrap();
        let desc =
            JointDesc::new(JointKind::Fixed, prev_end, DVec3::new(-l / 2.0, 0.0, 0.0), DVec3::X).with_member(member);
        joints.push(w.add_joint(prev, bar, &desc).unwrap());
        prev = bar;
        prev_end = DVec3::new(l / 2.0, 0.0, 0.0);
    }
    let tip = prev;
    let at = w.pose(tip).unwrap().position + DVec3::X * (l / 2.0);
    w.apply_force(tip, DVec3::Y * 1400.0, at);
    w.step();
    let first = joints.iter().filter(|&&j| w.is_broken(j)).count();
    for _ in 0..60 {
        w.step();
    }
    let all = joints.iter().filter(|&&j| w.is_broken(j)).count();
    assert_eq!((first, all), (1, 1), "{first} welds broke at the push, {all} in all");
}
