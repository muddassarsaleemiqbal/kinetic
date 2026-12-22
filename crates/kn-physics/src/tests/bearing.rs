//! Pins whose friction follows their load (`world/bearing.rs`), against `μ r N` by hand.

use kn_math::DVec3;
use kn_units::{Meters, NewtonMeters};

use super::joint_here;
use crate::{
    BodyDesc, BodyId, Drive, JointFriction, JointId, JointKind, Material, PlainBearing, Pose, Settings, Shape, World,
};

const G: f64 = 9.806_65;
const BUSH: PlainBearing = PlainBearing { radius: Meters::new(0.04), friction: 0.15 };

/// A steel block of `size` hung on a pin along `z` through `pin`, turning at `spin` rad/s, in a bush.
fn hung(size: DVec3, pin: DVec3, spin: f64) -> (World, BodyId, JointId, f64) {
    let mut w = World::new(Settings { gravity: DVec3::NEG_Y * G, ..Settings::default() });
    let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(pin));
    let post = w.add_body(&post).unwrap();
    let mut block = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::IDENTITY);
    block.angular_velocity = DVec3::Z * spin;
    let block = w.add_body(&block).unwrap();
    let desc = joint_here(&w, JointKind::Hinge { limits: None }, post, block, pin, DVec3::Z);
    let joint = w.add_joint(post, block, &desc).unwrap();
    assert!(w.set_joint_bearing(joint, Some(BUSH)));
    (w, block, joint, size.x * size.y * size.z * 7850.0)
}

/// A block spinning about its middle is slowed by `μ r m g / I`, by twice that under twice the load, by a loose pin's bush as by a
/// tight one's, and with 20 N·m of drag of its own by the two together.
#[test]
fn a_loaded_pin_rubs_by_its_load() {
    let size = DVec3::splat(0.3);
    for (press, loose, own) in [(0.0, false, 0.0), (1.0, false, 0.0), (1.0, true, 0.0), (0.0, false, 20.0)] {
        let (mut w, block, joint, mass) = hung(size, DVec3::ZERO, 8.0);
        assert!(!loose || w.set_joint_clearance(joint, Meters::new(1e-4)));
        let friction = JointFriction { torque: NewtonMeters::new(own), ..JointFriction::default() };
        assert!(w.set_joint_friction(joint, friction));
        let run = |w: &mut World| {
            for _ in 0..60 {
                let at = w.pose(block).unwrap().position;
                w.apply_force(block, DVec3::NEG_Y * press * mass * G, at);
                w.step();
            }
            w.velocity(block).unwrap().1.z
        };
        // The loose one drops its clearance first.
        let (from, to) = (run(&mut w), run(&mut w));
        let inertia = mass * size.x * size.x / 6.0;
        let torque = BUSH.friction * BUSH.radius.value() * mass * G * (1.0 + press) + own;
        let slowed = (from - to) / 0.25 * inertia;
        assert!((slowed / torque - 1.0).abs() < 2e-3, "{press} {loose} {own}: {slowed} of {torque} N·m");
        assert_eq!(w.faults(), 0);
    }
}

/// A lever out level from its pin, its weight `W` at half a metre, stays where it is while what holds it is within `μ r W` of
/// `W / 2`, up or down, and moves past that. Its bush taken away, the least bit moves it.
#[test]
fn a_boom_stands_in_its_pins_friction() {
    let moved = |off: f64, bush: bool| {
        let (mut w, block, joint, mass) = hung(DVec3::new(1.0, 0.1, 0.1), DVec3::X * -0.5, 0.0);
        assert!(bush || w.set_joint_bearing(joint, None));
        let grip = BUSH.friction * BUSH.radius.value() * mass * G;
        for n in 0..240 {
            // Balanced first: a pin rubs by the load of the step before.
            let torque = NewtonMeters::new(mass * G * 0.5 + if n < 4 { 0.0 } else { off * grip });
            w.set_joint_drive(joint, Drive::Torque { torque, damping: Default::default() });
            w.step();
        }
        w.pose(block).unwrap().position.y
    };
    assert!(moved(0.95, true).abs() < 1e-6 && moved(-0.95, true).abs() < 1e-6);
    assert!(moved(1.1, true) > 1e-3 && moved(-1.1, true) < -1e-3);
    assert!(moved(0.1, false) > 1e-3);
}
