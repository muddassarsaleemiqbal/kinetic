use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use crate::{Part, Parts, Shape};

/// Two cubes of 1 m side by side along x, meeting at x = 0, their tops level.
fn pair() -> Parts {
    let cube = Shape::cuboid(DVec3::ONE);
    Parts::new(vec![Part::new(cube, DVec3::X * -0.5), Part::new(cube, DVec3::X * 0.5)]).unwrap()
}

/// At the seam of two cubes the face between them pushes nothing; its edge with the top pushes up, not askew; the tops
/// and the outer sides push as they are.
#[test]
fn a_face_between_two_parts_is_inside_the_body() {
    let parts = pair();
    let askew = DVec3::new(1.0, 1.0, 0.0).normalize();
    // Of the left cube: its right side, a hair below the top and at mid height; then the edge.
    assert_eq!(parts.outward(0, DVec3::new(0.0, 0.499, 0.1), DVec3::X), None);
    assert_eq!(parts.outward(0, DVec3::new(0.0, 0.0, 0.1), DVec3::X), None);
    let up = parts.outward(0, DVec3::new(0.0, 0.5, 0.1), askew).unwrap();
    assert!((up - DVec3::Y).length() < 1e-12, "{up}");
    assert_eq!(parts.outward(0, DVec3::new(-0.2, 0.5, 0.1), DVec3::Y), Some(DVec3::Y));
    assert_eq!(parts.outward(0, DVec3::new(-1.0, 0.5, 0.1), -DVec3::X), Some(-DVec3::X));
    // The right cube 10 cm lower: the left one's side is a step there.
    let low = DVec3::new(0.5, -0.1, 0.0);
    let step = Parts::new(vec![parts.list()[0], Part::new(Shape::cuboid(DVec3::ONE), low)]).unwrap();
    assert_eq!(step.outward(0, DVec3::new(0.0, 0.49, 0.1), DVec3::X), Some(DVec3::X));
}

/// The box round the parts holds a turned one's corners, the volume is theirs summed, and a frame seen from another
/// and back is the same; no parts, or one with no size or a place that is no number, is refused.
#[test]
fn parts_are_bounded_moved_and_checked() {
    let turned = Part::new(Shape::cuboid(DVec3::new(2.0, 0.2, 0.2)), DVec3::new(0.0, 1.0, 0.0))
        .turned(DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2));
    let ball = Part::new(Shape::Sphere { radius: Meters::new(0.5) }, DVec3::X * 3.0);
    let parts = Parts::new(vec![turned, ball]).unwrap();
    let Shape::Box { half_extents: h } = parts.around() else { panic!("not a box") };
    assert!((h - DVec3::new(3.5, 2.0, 0.5)).length() < 1e-12, "{h}");
    let volume = 0.08 + 4.0 / 3.0 * core::f64::consts::PI * 0.125;
    assert!((parts.volume().value() - volume).abs() < 1e-12);
    let (origin, turn) = (DVec3::new(0.3, -0.2, 0.7), DQuat::from_rotation_y(0.4));
    let back = parts.seen_from(origin, turn).seen_from(turn.conjugate() * -origin, turn.conjugate());
    for (p, q) in parts.list().iter().zip(back.list()) {
        assert!((p.at - q.at).length() < 1e-12 && p.turn.dot(q.turn).abs() > 1.0 - 1e-12);
    }
    let thin = Part::new(Shape::cuboid(DVec3::new(1.0, 0.0, 1.0)), DVec3::ZERO);
    let lost = Part::new(Shape::cuboid(DVec3::ONE), DVec3::NAN);
    assert!(Parts::new(Vec::new()).is_none() && Parts::new(vec![thin]).is_none() && Parts::new(vec![lost]).is_none());
}
