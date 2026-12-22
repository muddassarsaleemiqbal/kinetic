//! A pin worn loose by its own swinging, against Archard's law integrated by hand.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::Meters;
use kn_wear::Bush;

use crate::WornPin;

/// A 62.8 kg lump on a metre's arm let go level swings down and up, half a turn, its pull on the pin `3 m g sin φ` (the
/// weight's part along the arm and `m v² / L`, `v² = 2 g L sin φ`), so the bush wears `k / (D L) · ½ D · 6 m g` a swing:
/// 0.48 mm of a soft, dry one, less what its own friction (`μ = 0.3`) takes: `2 · 3 μ r / L · ∫(1 − cos φ) dφ` of the 6. New with 0.2 mm, it is a tight hinge until it has 0.4 and loose from there, and its lump
/// then hangs a clearance lower.
#[test]
fn a_swinging_arm_wears_its_pin_loose_as_archard_says() {
    let mut w = World::default();
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let lump = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::X))).unwrap();
    let pin = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::NEG_X, DVec3::Z);
    let pin = w.add_joint(post, lump, &pin).unwrap();
    let mut bush = Bush::new(Meters::new(0.05), Meters::new(0.05), 4.3e-10, Meters::new(2e-4));
    bush.grease = 0.0;
    let wear = bush.wear_now();
    let mut worn = WornPin::new(pin, bush);
    let weight = 0.2_f64.powi(3) * 7850.0 * 9.806_65;
    let hand = wear / (0.05 * 0.05) * 0.025 * (6.0 - 6.0 * 0.3 * 0.025 * core::f64::consts::PI) * weight;
    let mut depth = 0.0;
    let mut loose_at = None;
    for _ in 0..600 {
        w.step();
        depth += worn.step(&mut w).value();
        if loose_at.is_none() && w.is_loop(pin) {
            loose_at = Some(worn.bush.clearance_now().value());
        }
        // The top of its swing on the far side.
        if w.pose(lump).unwrap().position.x < -0.5 && w.velocity(lump).unwrap().0.y <= 0.0 {
            break;
        }
    }
    assert!((depth / hand - 1.0).abs() < 0.03, "{depth} m worn, {hand} by hand");
    let at = loose_at.unwrap();
    assert!((4e-4..4.1e-4).contains(&at), "loose from {at} m");
    let play = worn.play().value();
    assert!((worn.bush.clearance_now().value() / play - 1.0) < 0.021 && w.faults() == 0);
    // Its anchors stand open by no more than that play.
    let pose = w.pose(lump).unwrap();
    let anchor = pose.position + pose.rotation * DVec3::NEG_X;
    assert!(anchor.length() < 1.001 * play && pose.rotation.angle_between(DQuat::IDENTITY) > 2.5);
}
