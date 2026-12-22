//! How fast an overlap is pushed out of a body that has a speed of its own ([`crate::World::set_push_out`]).

use kn_math::DVec3;
use kn_units::MetersPerSecond;

use super::ground;
use crate::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape, World};

/// A lone box and a hinged pair, each started 0.1 m into the ground, rise no faster than they may and leave it with no
/// speed; a box beside them with no speed of its own comes out faster.
#[test]
fn an_overlap_is_pushed_out_no_faster_than_its_body_may_be() {
    let mut w = World::default();
    ground(&mut w);
    let mut put = |x: f64| {
        let shape = Shape::cuboid(DVec3::splat(0.4));
        w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(x, 0.1, 0.0)))).unwrap()
    };
    let (slow, common, a, b) = (put(0.0), put(2.0), put(4.0), put(4.5));
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::X * 0.25, DVec3::X * -0.25, DVec3::Z);
    w.add_joint(a, b, &hinge).unwrap();
    for body in [slow, a, b] {
        assert!(w.set_push_out(body, Some(MetersPerSecond::new(0.5))));
    }
    assert!(!w.set_push_out(slow, Some(MetersPerSecond::new(0.0))));
    let h = w.settings().step.value();
    let height = |w: &World, b| w.pose(b).unwrap().position.y;
    let mut fastest = [0.0; 4];
    for _ in 0..240 {
        let before = [slow, common, a, b].map(|b| height(&w, b));
        w.step();
        for ((most, body), was) in fastest.iter_mut().zip([slow, common, a, b]).zip(before) {
            *most = kn_math::det::max(*most, (height(&w, body) - was) / h);
        }
    }
    let [s, c, x, y] = fastest;
    assert!(s <= 0.501 && x <= 0.501 && y <= 0.501 && s > 0.45 && c > 1.5 * s, "{fastest:?}");
    for body in [slow, common, a, b] {
        assert!((height(&w, body) - 0.2).abs() < 2e-3 && w.velocity(body).unwrap().0.length() < 1e-3);
    }
}
