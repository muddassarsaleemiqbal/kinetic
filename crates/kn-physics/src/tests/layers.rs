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
