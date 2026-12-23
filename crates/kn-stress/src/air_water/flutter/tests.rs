//! The tunnel's sprung wing.

use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

use super::Sprung;

fn stood(leaded: bool) -> Sprung {
    let mut world = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(14.0, 0.2, 8.0));
    let floor = world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).unwrap();
    Sprung::new(world, floor, leaded).unwrap()
}

/// It hardly stirs at 40 m/s, flutters at 45 as far as its stalling lets it, and past that breaks its spar within a few swings; with lead in its nose it
/// stands at 60. (Strip theory, whose wing has no tips to spill its lift, has it flutter from 33 and from 87.)
#[test]
fn it_flutters_and_breaks_until_its_nose_is_leaded() {
    let blown = |leaded: bool, wind: f64| {
        let mut s = stood(leaded);
        (0..300).for_each(|_| s.frame(wind, (1.225, 1.789e-5, 340.3)));
        s
    };
    let calm = blown(false, 40.0);
    assert!(calm.sway() < 0.1 && !calm.broken(), "{}", calm.sway());
    let swings = blown(false, 45.0);
    assert!(swings.sway() > 0.4 && swings.sway() < 1.2 && !swings.broken(), "{}", swings.sway());
    let breaks = blown(false, 55.0);
    assert!(breaks.broken() && breaks.tip().is_none());
    let leaded = blown(true, 60.0);
    assert!(leaded.sway() < 0.3 && !leaded.broken(), "{}", leaded.sway());
}
