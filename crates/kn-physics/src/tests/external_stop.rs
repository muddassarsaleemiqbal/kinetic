//! A compliant row pressing a joint onto its stop (issue #156): what it pushes stands, still.

use kn_math::DVec3;
use kn_units::Meters;

use crate::{
    BodyDesc, ExternalKind, JointDesc, JointKind, JointMotion, Material, Pose, RowSide, Settings, Shape, World,
};

/// A 120 kg steel block on a slider along x whose lower stop it stands on, pressed there by a spring of 1 MN/m compressed
/// 0.1 m on the slider's coordinate or through the block's centre (a crawler's idler and its recoil spring), let be or pulled
/// off the stop by 600 m/s² besides, which leaves 28 kN on it. It stands there, and the spring holds its 100 kN. Put on the
/// body, its push once bled to 0.03 N in 200 steps, and it read 0.5 m/s standing still.
#[test]
fn a_block_a_spring_presses_on_its_stop_stands_still() {
    for (on_body, pull) in [(false, 0.0), (true, 0.0), (false, 600.0), (true, 600.0)] {
        let mut w = World::new(Settings { gravity: DVec3::new(pull, -9.81, 0.0), ..Settings::default() });
        let shape = Shape::cuboid(DVec3::splat(0.248));
        let post = w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(DVec3::Y * 2.0))).unwrap();
        let block = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y))).unwrap();
        let slider = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(0.1)]) };
        let joint = w.add_joint(post, block, &JointDesc::new(slider, DVec3::NEG_Y, DVec3::ZERO, DVec3::X)).unwrap();
        let side = if on_body {
            RowSide::Body { body: block, force: DVec3::X, point: DVec3::Y, moment: DVec3::ZERO }
        } else {
            RowSide::Joint { joint, j: DVec3::X }
        };
        let (least, most) = (f64::NEG_INFINITY, f64::INFINITY);
        let spring = ExternalKind::Compliant { stiffness: 1e6, damping: 0.0, position: 0.1, least, most };
        let row = w.add_external_row(&[side], spring).unwrap();
        for _ in 0..480 {
            w.wake(block);
            w.step();
        }
        let Some(JointMotion::Sliding { travel, rate }) = w.joint_motion(joint) else { panic!("not a slider") };
        assert!(travel.value().abs() < 1e-9 && rate.value().abs() < 1e-8, "{on_body}: {travel:?} {rate:?}");
        let force = w.external_row_force(row).unwrap();
        assert!((force / -1e5 - 1.0).abs() < 1e-6, "{on_body}, {pull}: {force} N");
    }
}
