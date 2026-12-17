//! Pieces a break leaves inside each other part without a push (`world/parting.rs`).

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// A 10 cm steel cube (7.85 kg) welded under a fixed block with its top 14 mm up inside the block, as a weld's two
/// parts may be built, by a 0.3 mm square weld its own weight breaks (77 N on 0.09 mm², 855 MPa against steel's
/// 470 MPa ultimate). Once the weld has broken, the cube falls free: each 1/240 s step its speed grows by exactly
/// g h = 9.806 65 / 240 m/s and it falls h times its mean speed (to rounding, 1e-9), above all while it is still inside
/// the block, which it leaves 0.053 s (13 steps) later, `√(2 × 0.014 / g)`. Broken apart, their contact found them
/// 14 mm deep and pushed the cube out of the block 0.42 mm a step faster than it fell; in a chain, such a push faulted
/// a 0.2 g link two steps after its weld broke (fuzz seed 100380, #43).
#[test]
fn pieces_a_weld_held_inside_each_other_part_without_a_push() {
    let mut w = World::new(Settings::default());
    let block = Pose::at(DVec3::new(0.0, 2.0, 0.0));
    let block = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, block)).unwrap();
    let top = 1.8 + 0.014;
    let cube = Pose::at(DVec3::new(0.0, top - 0.05, 0.0));
    let cube = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, cube)).unwrap();
    let weld = Member { section: Section::Rectangle { y: Meters::new(3e-4), z: Meters::new(3e-4) }, ..weld() };
    let desc = JointDesc::new(JointKind::Fixed, DVec3::new(0.0, top - 2.0, 0.0), DVec3::Y * 0.05, DVec3::X);
    let joint = w.add_joint(block, cube, &desc.with_member(weld)).unwrap();
    let mut steps = 0;
    while !w.is_broken(joint) && steps < 10 {
        w.step();
        steps += 1;
    }
    assert!(w.is_broken(joint), "the weld held");
    let (h, g) = (w.settings().step.value(), 9.806_65);
    let (mut v, mut y) = (w.velocity(cube).unwrap().0.y, w.pose(cube).unwrap().position.y);
    let (mut worst, mut off): (f64, f64) = (0.0, 0.0);
    for _ in 0..20 {
        w.step();
        let (now, at) = (w.velocity(cube).unwrap().0.y, w.pose(cube).unwrap().position.y);
        worst = worst.max((now - v + g * h).abs());
        off = off.max((at - y - h * (v + now) / 2.0).abs());
        (v, y) = (now, at);
    }
    let below = 1.8 - (w.pose(cube).unwrap().position.y + 0.05);
    println!(
        "broke at step {steps}; worst step off free fall {worst:.3e} m/s, {off:.3e} m; now {below:.4} m below the block"
    );
    assert_eq!(w.faults(), 0);
    assert!(below > 0.0, "still inside the block");
    assert!(worst <= 1e-9, "a step off free fall by {worst:.3e} m/s");
    assert!(off <= 1e-9, "a step off free fall by {off:.3e} m");
}

/// Steel as a member's material.
fn weld() -> Member {
    Member { section: Section::Rectangle { y: Meters::new(0.03), z: Meters::new(0.03) }, material: Material::STEEL }
}
