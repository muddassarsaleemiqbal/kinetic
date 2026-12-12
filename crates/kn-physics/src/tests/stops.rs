//! Joint stops: a stop's row is there whenever the step could reach the stop.

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, JointKind, Material, Pose, Settings, Shape, World};

/// The round 15 review's finding 5: two equal steel rotors, each hinged about x to its own post, geared 1:1 the same
/// way, no gravity; the first at rest with its upper stop at `stop`, the second turning at 57.6 rad/s (0.24 rad a 240
/// Hz step, under the 0.25 rad that splits a step). The first's free motion leaves it at zero, outside the stop
/// rows' 0.1 rad margin, so it had no stop row: the coupling took both to 28.8 rad/s and 0.12 rad, 0.01 rad past
/// the stop. A coupled joint keeps its stop rows: the first stays at or inside its stop from the first step, with
/// the stop just outside the margin and just inside it.
#[test]
fn a_coupling_does_not_turn_a_joint_past_its_stop() {
    use crate::{CouplingDesc, JointMotion};
    use kn_units::Radians;
    for stop in [0.11, 0.099] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let rotor = |w: &mut World, z: f64, limits: Option<[Radians; 2]>, spin: f64| {
            let at = DVec3::new(0.0, 2.0, z);
            let post = Shape::cuboid(DVec3::splat(0.1));
            let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at - DVec3::X * 0.2))).unwrap();
            let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
            let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
            desc.angular_velocity = DVec3::X * spin;
            let body = w.add_body(&desc).unwrap();
            let d = super::joint_here(w, JointKind::Hinge { limits }, post, body, at - DVec3::X * 0.1, DVec3::X);
            w.add_joint(post, body, &d).unwrap()
        };
        let a = rotor(&mut w, 0.0, Some([Radians::new(-1.0), Radians::new(stop)]), 0.0);
        let b = rotor(&mut w, 1.0, None, 57.6);
        w.add_coupling(&CouplingDesc { terms: vec![(a, 1.0), (b, -1.0)] }).unwrap();
        for n in 0..4 {
            w.step();
            let Some(JointMotion::Turning { angle, .. }) = w.joint_motion(a) else { panic!("not a hinge") };
            assert!(angle.value() <= stop + 1e-9, "stop {stop}, step {n}: the first rotor at {} rad", angle.value());
        }
    }
}
