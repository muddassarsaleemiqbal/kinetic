//! A tree's motion does not depend on which of its links is the root (#43).

use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use crate::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

/// Seed 100756's links 7 to 9, laid along x 10 m up: a 1 g capsule, a 79 g cylinder and a 7.6 kg box, each on a
/// ball at the next one's end, the capsule turning at 36 rad/s about its ball and the rest at rest. Rooted at the
/// capsule (`capsule_root`) or at the cylinder. Returns the world and the capsule.
fn chain(substeps: usize, capsule_root: bool) -> (World, BodyId) {
    let mut w = World::new(Settings { step: Seconds::new(1.0 / 60.0), substeps, ..Settings::default() });
    let parts = [
        (Shape::Capsule { half_length: Meters::new(0.0252), radius: Meters::new(0.0162) }, 0.0414, 9.688e-4),
        (Shape::Cylinder { half_length: Meters::new(0.0122), radius: Meters::new(0.0149) }, 0.0122, 0.0790),
        (Shape::Box { half_extents: DVec3::new(0.0833, 0.0865, 0.0647) }, 0.0833, 7.56),
    ];
    let mut at = DVec3::new(0.0, 10.0, 0.0);
    let mut bodies = Vec::new();
    for (shape, half, kg) in parts {
        let density = KilogramsPerCubicMeter::new(kg / shape.volume().value());
        let pose = Pose::new(at + DVec3::X * half, DQuat::IDENTITY);
        let mut d = BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose);
        if bodies.is_empty() {
            // Turning about the ball at its +x end, which stays still.
            d.angular_velocity = DVec3::new(0.0, 20.0, 30.0);
            d.velocity = d.angular_velocity.cross(DVec3::new(-half, 0.0, 0.0));
        }
        bodies.push((w.add_body(&d).unwrap(), half));
        at += DVec3::X * (2.0 * half);
    }
    let ball = |parent_half: f64, child_half: f64| {
        JointDesc::new(JointKind::Ball, DVec3::X * parent_half, DVec3::X * -child_half, DVec3::X)
    };
    let [(capsule, hc), (cylinder, hy), (block, hb)] = bodies[..] else { unreachable!() };
    if capsule_root {
        w.add_joint(capsule, cylinder, &ball(hc, hy)).unwrap();
    } else {
        w.add_joint(cylinder, capsule, &JointDesc::new(JointKind::Ball, DVec3::X * -hy, DVec3::X * hc, DVec3::X))
            .unwrap();
    }
    w.add_joint(cylinder, block, &ball(hy, hb)).unwrap();
    // Its sweep would strike the block: the free motion alone is compared.
    w.ignore_contacts(capsule, block);
    (w, capsule)
}

/// The capsule's angular velocity after `steps` steps.
fn spin(substeps: usize, capsule_root: bool, steps: u32) -> DVec3 {
    let (mut w, capsule) = chain(substeps, capsule_root);
    for _ in 0..steps {
        w.step();
    }
    w.velocity(capsule).unwrap().1
}

/// Falling free for a quarter of a second at 60 Hz × 4, the capsule turns as it does at 60 Hz × 64, to 0.5 %, whichever
/// link is the root. Rooted at the capsule, the light-link armature (`kn-articulation`, `stiff.rs`) took the tree to
/// hang from it and gave the cylinder's ball an armature 20 times the capsule's own inertia: the capsule turned 8.6 %
/// fast. In seed 100756, lying on the block, it pressed on it at 1.8 N where 0.1 N held it, and its spin pumped to
/// 3,700 rad/s.
#[test]
fn a_light_root_turns_as_it_would_rooted_elsewhere() {
    let reference = spin(64, false, 15);
    for capsule_root in [true, false] {
        let w = spin(4, capsule_root, 15);
        let off = (w - reference).length() / reference.length();
        assert!(off < 5e-3, "rooted at the capsule {capsule_root}: {w} against {reference}, off by {off:.2e}");
    }
}
