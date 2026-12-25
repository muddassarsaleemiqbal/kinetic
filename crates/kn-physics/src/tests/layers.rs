//! Contact layers (`world/layers.rs`): which kinds of body touch which.

use kn_math::DVec3;

use super::{ground, sixtieth};
use crate::{BodyDesc, ContactLayers, Material, Pose, Settings, Shape, World};

/// The ground's layer, and a tyred wheel's, which touches every layer but the ground's.
const GROUND: u32 = 1 << 2;
const TYRED: ContactLayers = ContactLayers { member: 1 << 1, touches: !GROUND };

/// A 0.4 m wheel dropped from 0.5 m on the ground, and a 0.2 m box dropped on it from 1 m above it. With the wheel kept
/// off the ground's layer it falls through freely, `y = y₀ − g t² / 2` (the box falling with it, at rest on it), and
/// the box still lands on it; left in the default layers it rests on the ground. The wheel and the box after 0.5 s.
fn drop(tyred: bool) -> (DVec3, DVec3) {
    let g = 9.81;
    let mut w = World::new(Settings { gravity: DVec3::new(0.0, -g, 0.0), ..Settings::default() });
    let floor = ground(&mut w);
    w.set_contact_layers(floor, ContactLayers { member: GROUND, touches: u32::MAX });
    let wheel_shape = Shape::Sphere { radius: kn_units::Meters::new(0.4) };
    let wheel = w.add_body(&BodyDesc::dynamic(wheel_shape, Material::STEEL, Pose::at(DVec3::Y * 0.9))).unwrap();
    let block = Shape::cuboid(DVec3::splat(0.2));
    let lid = w.add_body(&BodyDesc::dynamic(block, Material::STEEL, Pose::at(DVec3::Y * 1.401))).unwrap();
    if tyred {
        w.set_contact_layers(wheel, TYRED);
    }
    for _ in 0..30 {
        sixtieth(&mut w);
    }
    (w.pose(wheel).unwrap().position, w.pose(lid).unwrap().position)
}

#[test]
fn a_wheel_kept_off_the_grounds_layer_falls_through_it_and_still_meets_the_rest() {
    let (wheel, lid) = drop(true);
    // Free fall for 0.5 s: 1.226 m (within a substep's integration error).
    let fallen = 0.9 - 0.5 * 9.81 * 0.25;
    assert!((wheel.y - fallen).abs() < 0.02, "the wheel at {} m, free fall to {fallen} m", wheel.y);
    assert!((lid.y - wheel.y - 0.501).abs() < 0.01, "the box {} m above the wheel's centre", lid.y - wheel.y);
    let (wheel, lid) = drop(false);
    assert!((wheel.y - 0.4).abs() < 0.01, "in the default layers the wheel rests on the ground, at {} m", wheel.y);
    assert!((lid.y - 0.9).abs() < 0.01, "and the box on it, at {} m", lid.y);
}

/// A fan's rotor on a wall, driven and pushed through a floor: with no layers it goes on through as it does with no floor at all, bit
/// for bit, and with a rider welded on it that keeps its layers it stops there.
#[test]
fn what_touches_nothing_goes_on_through_a_floor_as_if_there_were_none() {
    use kn_articulation::{Drive, JointDesc, JointKind};
    use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};
    let turned = |floor: bool, blade: ContactLayers| {
        let mut w = World::new(Settings::default());
        let wall = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(DVec3::Y * 0.9));
        let wall = w.add_body(&wall).unwrap();
        if floor {
            ground(&mut w);
        }
        let bar = Shape::cuboid(DVec3::new(0.6, 0.02, 0.05));
        let bar = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, Pose::at(DVec3::Y * 0.9))).unwrap();
        let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
        hinge.anchor_parent = DVec3::ZERO;
        let joint = w.add_joint(wall, bar, &hinge).unwrap();
        // A tip that reaches the floor.
        let tip = Shape::cuboid(DVec3::new(0.6, 0.02, 0.05));
        let tip = w.add_body(&BodyDesc::dynamic(tip, Material::STEEL, Pose::at(DVec3::new(0.7, 0.9, 0.0)))).unwrap();
        let weld = JointDesc::new(JointKind::Fixed, DVec3::X * 0.7, DVec3::ZERO, DVec3::Z);
        w.add_joint(bar, tip, &weld).unwrap();
        w.set_contact_layers(bar, ContactLayers::NONE);
        w.set_contact_layers(tip, blade);
        let drive = Drive::Torque { torque: NewtonMeters::new(-60.0), damping: NewtonMeterSecondsPerRadian::new(2.0) };
        let mut lowest = f64::INFINITY;
        for _ in 0..120 {
            w.set_joint_drive(joint, drive);
            w.apply_force(bar, DVec3::Y * -30.0, DVec3::X * 0.3);
            w.step();
            lowest = lowest.min(w.pose(tip).unwrap().position.y);
        }
        (w.pose(tip).unwrap(), lowest)
    };
    let free = turned(false, ContactLayers::NONE);
    assert_eq!(turned(true, ContactLayers::NONE), free);
    assert!(free.1 < 0.21, "it turned down through where the floor stands: {free:?}");
    let met = turned(true, ContactLayers::DEFAULT);
    assert!(met.1 > free.1 + 0.05, "{met:?} against {free:?}");
}
