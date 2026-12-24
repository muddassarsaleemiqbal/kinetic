//! A break's cost to whatever broke it, measured at two step rates (the quality gate's row R7).
//!
//! A weld is checked at the end of the step and removed for the next one (§105, §109), so whatever breaks it is held
//! by it for the whole of the step it breaks in. The ram below therefore loses to the weld what a step's worth of its
//! push comes to, which is four times as much at 240 Hz as at 960: measured on 2026-12-24, 2.3378 m/s against 0.6814,
//! 243 % apart where the gate allows 5 %. The test is ignored until a break lands inside its own step (decision
//! §1451).

use kn_math::DVec3;
use kn_units::{Meters, Seconds};

use crate::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// A 50 kg ram at 5 m/s, in no gravity, meeting the free end of a 0.2 m steel bar welded to a wall by a 20 mm square
/// weld, stepped at `hertz` for at most `steps` steps. Returns the ram's speed once the weld has broken and the bar
/// is free.
fn ram_through_a_weld(hertz: f64, steps: usize) -> f64 {
    let mut w = World::new(Settings {
        gravity: DVec3::ZERO,
        step: Seconds::new(1.0 / hertz),
        substeps: 1,
        ..Settings::default()
    });
    let wall = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::CONCRETE, Pose::at(DVec3::ZERO)))
        .unwrap();
    let bar = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::new(0.1, 0.025, 0.025)),
            Material::STEEL,
            Pose::at(DVec3::new(0.5, 0.0, 0.0)),
        ))
        .unwrap();
    let member = Member {
        section: Section::Rectangle { y: Meters::new(0.02), z: Meters::new(0.02) },
        material: Material::STEEL,
    };
    let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.4, 0.0, 0.0), DVec3::new(-0.1, 0.0, 0.0), DVec3::X)
        .with_member(member);
    let weld = w.add_joint(wall, bar, &weld).unwrap();
    let ram = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::splat(0.15)),
            Material::STEEL,
            Pose::at(DVec3::new(0.62, 0.3, 0.0)),
        ))
        .unwrap();
    w.launch(ram, Pose::at(DVec3::new(0.62, 0.3, 0.0)), (DVec3::new(0.0, -5.0, 0.0), DVec3::ZERO), &[]).ok();
    for _ in 0..steps {
        w.step();
        if w.is_broken(weld) {
            // One more step, so that the bar is free and no longer pushing back through the weld.
            w.step();
            break;
        }
    }
    w.velocity(ram).map_or(0.0, |v| v.0.length())
}

#[test]
#[ignore = "row R7: a weld is removed only for the step after the one it breaks in, so the cost follows the step"]
fn a_break_costs_the_ram_the_same_at_either_rate() {
    let (slow, fast) = (ram_through_a_weld(240.0, 24), ram_through_a_weld(960.0, 96));
    let (lost_slow, lost_fast) = (5.0 - slow, 5.0 - fast);
    let off = (lost_slow - lost_fast).abs() / lost_fast.max(1e-9);
    assert!(
        off <= 0.05,
        "the ram keeps {slow:.4} m/s at 240 Hz and {fast:.4} at 960 Hz, so the break costs it {lost_slow:.4} and \
         {lost_fast:.4} m/s: {:.0} % apart",
        off * 100.0
    );
}
