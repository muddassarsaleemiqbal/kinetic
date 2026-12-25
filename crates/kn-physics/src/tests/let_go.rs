//! What a sleeper stands on taken from under it by hand, in every way but removing it (`rest.rs`): it wakes and falls.

use kn_math::DVec3;

use crate::{BodyDesc, BodyId, ContactLayers, Material, Pose, Settings, Shape, World};

/// A 0.2 m steel box asleep on a slab, fixed or itself asleep on the ground: the world, the slab and the box.
fn asleep_on_a_slab(fixed: bool, every: usize) -> (World, BodyId, BodyId) {
    let mut w = World::new(Settings { detect_steps: every, ..Settings::default() });
    super::ground(&mut w);
    let shape = Shape::cuboid(DVec3::new(1.0, 2.0, 1.0));
    let at = Pose::at(DVec3::Y);
    let slab =
        if fixed { BodyDesc::fixed(shape, Material::STEEL, at) } else { BodyDesc::dynamic(shape, Material::STEEL, at) };
    let slab = w.add_body(&slab).unwrap();
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let boxed = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::Y * 2.1))).unwrap();
    for _ in 0..240 {
        w.step();
    }
    assert!(w.is_asleep(boxed), "not asleep after 1 s");
    (w, slab, boxed)
}

/// A sleeper's support moved away, or the two told not to touch (as a pair, as one group, by their layers), takes the
/// contact it rested by with it, and nothing awake was left to wake it: it hung in the air. Each falls freely, `½ g t²`
/// (0.306 m in 0.25 s, to 1 mm), its support fixed or a body asleep under it.
#[test]
fn a_sleeper_let_go_falls() {
    type Way = fn(&mut World, BodyId, BodyId);
    let away = |w: &mut World, slab: BodyId, _: BodyId| {
        w.teleport(slab, Pose::at(DVec3::new(9.0, 1.0, 0.0)), DVec3::ZERO, DVec3::ZERO).unwrap();
    };
    let ways: [(&str, Way); 4] = [
        ("moved away", away),
        ("not to touch", |w, slab, boxed| w.ignore_contacts(slab, boxed)),
        ("one group", |w, slab, boxed| {
            w.set_group(slab, 7);
            w.set_group(boxed, 7);
        }),
        ("by layers", |w, _, boxed| w.set_contact_layers(boxed, ContactLayers { member: 2, touches: 2 })),
    ];
    for (name, way) in ways {
        for (fixed, every) in [(true, 1), (true, 4), (false, 1), (false, 4)] {
            let (mut w, slab, boxed) = asleep_on_a_slab(fixed, every);
            let before = w.pose(boxed).unwrap().position.y;
            way(&mut w, slab, boxed);
            for _ in 0..60 {
                w.step();
            }
            let fell = before - w.pose(boxed).unwrap().position.y;
            let expected = 0.5 * 9.806_65 * 0.25 * 0.25;
            assert!((fell - expected).abs() < 1e-3, "{name}, fixed {fixed}, every {every}: fell {fell} m");
        }
    }
}

/// A fixed slab set by hand 50 mm into a box asleep on it, as a door or a lift's floor put where someone stands: the
/// box wakes and is pushed out, and stands on the slab where that is now, to 2 mm.
#[test]
fn a_fixed_body_moved_into_a_sleeper_wakes_it() {
    for every in [1, 4] {
        let (mut w, slab, boxed) = asleep_on_a_slab(true, every);
        w.teleport(slab, Pose::at(DVec3::Y * 1.05), DVec3::ZERO, DVec3::ZERO).unwrap();
        for _ in 0..240 {
            w.step();
        }
        let y = w.pose(boxed).unwrap().position.y;
        assert!((y - 2.15).abs() < 2e-3, "every {every}: it stands at {y} m");
    }
}
