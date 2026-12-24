use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use crate::{BodyDesc, Material, Pose, Shape, World};

/// No impact between two bodies turns either faster than their speeds could give ([`World::could_turn`]): a heap of rods,
/// plates and balls of many sizes thrown together, every pair at every step.
#[test]
fn no_impact_turns_a_body_more_than_its_bound() {
    let mut world = World::default();
    let floor = Shape::Box { half_extents: DVec3::new(20.0, 0.5, 20.0) };
    world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).unwrap();
    for i in 0..60_u32 {
        let (f, size) = (f64::from(i), 0.05 * f64::from(1 + i % 7));
        let shape = match i % 3 {
            0 => Shape::Box { half_extents: DVec3::new(size, 0.02, 0.3 * size) },
            1 => Shape::Capsule { half_length: Meters::new(2.0 * size), radius: Meters::new(0.01) },
            _ => Shape::Sphere { radius: Meters::new(size) },
        };
        let at = DVec3::new(f64::from(i % 4) * 0.4, 0.4 + 0.35 * f64::from(i / 4), f64::from(i % 5) * 0.3);
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, DQuat::from_rotation_z(0.7 * f)));
        desc.velocity = DVec3::new((1.3 * f).sin() * 6.0, -8.0, (2.1 * f).cos() * 6.0);
        desc.angular_velocity = DVec3::new((0.9 * f).cos(), (1.7 * f).sin(), 0.4) * 15.0;
        world.add_body(&desc).unwrap();
    }
    let step = world.settings().step.value();
    let (mut most, mut hits) = (0.0_f64, 0);
    for _ in 0..240 {
        for pair in world.contacts.pairs() {
            let bodies = [pair.a, pair.b];
            let (poses, links) = (bodies.map(|b| world.pose_of(b)), bodies.map(|b| world.link_of(b)));
            let bound = world.could_turn(bodies, (&poses, &links));
            for p in world.contacts.points_of(pair) {
                let turn = world.point_impact(bodies, (&poses, &links), p, step);
                assert!(turn <= bound, "{turn} rad/s from an impact that could give {bound}");
                most = most.max(turn / bound.max(1e-300));
                hits += usize::from(turn > 0.0);
            }
        }
        world.step();
    }
    assert!(hits > 1000 && most > 0.05, "{hits} impacts, at most {most} of the bound");
}
