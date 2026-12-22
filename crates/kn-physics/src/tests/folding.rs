//! Jointed bodies that touch each other away from their joint (`world/folding.rs`): a rig folded on its coupling.

use kn_math::{DVec3, det};
use kn_units::Meters;

use super::joint_here;
use crate::{Assembly, BodyDesc, JointId, JointKind, JointMotion, Material, Part, Pose, Settings, Shape, World};

/// The turn at which the trailer's flat front meets the tractor's rear corner: the front stands `f` = 0.8 m from the
/// hinge and the corner lies 0.5 m behind it and 1 m to a side, so `sin a − 0.5 cos a = f`, `a = asin(f/√1.25) + atan 0.5`.
fn meets() -> f64 {
    det::asin(0.8 / det::sqrt(1.25)) + det::atan2(0.5, 1.0)
}

/// A fixed tractor and a trailer 2 m wide on a hinge that turns in plan, in no gravity; the pin's plates lie 0.1 m
/// inside each other at the hinge, as a coupling's do. The trailer is pushed round by a couple of 100 kN·m.
fn folded(folds: bool, steps: usize) -> (World, JointId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let slick = Material { friction: 0.0, ..Material::STEEL };
    let boxed = |from: [f64; 3], to: [f64; 3]| {
        let (a, b) = (DVec3::from_array(from), DVec3::from_array(to));
        (Part::new(Shape::cuboid(b - a), (a + b) * 0.5), Material::STEEL)
    };
    let front = [boxed([-4.5, -0.5, -1.0], [-0.5, 0.5, 1.0]), boxed([-0.6, -0.1, -0.1], [0.1, 0.1, 0.1])];
    let rear = [boxed([0.8, -0.5, -1.0], [8.8, 0.5, 1.0]), boxed([-0.1, -0.1, -0.1], [0.9, 0.1, 0.1])];
    let still = BodyDesc::fixed(Shape::cuboid(DVec3::ONE), slick, Pose::IDENTITY);
    let tractor = w.add_assembly(&Assembly::of(&front).unwrap(), &still).unwrap().0;
    let moving = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), slick, Pose::IDENTITY);
    let (trailer, frame) = w.add_assembly(&Assembly::of(&rear).unwrap(), &moving).unwrap();
    let desc = joint_here(&w, JointKind::Hinge { limits: None }, tractor, trailer, DVec3::ZERO, DVec3::Y);
    let pin = w.add_joint(tractor, trailer, &desc).unwrap();
    if folds {
        assert!(w.set_joint_folding(pin, Some(Meters::new(0.3))));
    }
    for _ in 0..steps {
        let at = w.pose(trailer).unwrap().compose(&frame.inverse());
        let (side, tail) = (at.rotation * DVec3::NEG_Z, at.transform_point(DVec3::X * 5.0));
        // Slowed by its own rate, so that it comes to rest on the tractor's corner.
        let rate = w.velocity(trailer).unwrap().1.y;
        w.apply_force(trailer, side * (2e4 - 1e5 * rate), tail);
        w.step();
    }
    (w, pin)
}

fn turned(w: &World, pin: JointId) -> f64 {
    let Some(JointMotion::Turning { angle, .. }) = w.joint_motion(pin) else { panic!("a hinge") };
    angle.value()
}

/// The rig folds until its trailer's front lies on the tractor's corner and no farther, that corner and the pin
/// between them bearing the couple: 100 kN·m over the corner's 0.781 m along the front, 128 kN. The plates at the pin,
/// inside each other all along, never push. Without folding the trailer goes through the tractor, as it did.
#[test]
fn a_folded_trailer_stops_on_its_tractors_corner() {
    let (w, pin) = folded(true, 7200);
    let (at, lever) = (turned(&w, pin).abs(), det::sqrt(1.25 - 0.64));
    assert!((at - meets()).abs() < 2e-3, "{at} against {}", meets());
    // The pin carries the corner's push and the 20 kN at the tail square to it.
    let held = w.joint_load(pin).unwrap().force.length();
    let hand = det::hypot(1e5 / lever, 2e4);
    assert!((held / hand - 1.0).abs() < 0.01, "{held} N against {hand}");
    assert_eq!(w.faults(), 0);
    let (mut w, pin) = folded(false, 7200);
    assert!(turned(&w, pin).abs() > meets() + 0.2);
    assert!(!w.set_joint_folding(pin, Some(Meters::new(f64::NAN))));
}
