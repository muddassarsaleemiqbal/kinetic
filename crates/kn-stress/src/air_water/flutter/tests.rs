//! The tunnel's sprung wing.

use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

use super::{Leaded, Sprung};

fn stood(leaded: Leaded) -> Sprung {
    let mut world = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(14.0, 0.2, 8.0));
    let floor = world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).unwrap();
    Sprung::new(world, floor, leaded).unwrap()
}

/// The wing after 5 s in a wind of `speed`.
fn blown(leaded: Leaded, speed: f64) -> Sprung {
    let mut s = stood(leaded);
    (0..300).for_each(|_| s.frame(speed, (1.225, 1.789e-5, 340.3)));
    s
}

/// It hardly stirs at 40 m/s, flutters at 45 as far as its stalling lets it, and past that breaks its spar within a few swings; with lead in its nose it
/// stands at 60. (Strip theory, whose wing has no tips to spill its lift, has it flutter from 33 and from 87.)
#[test]
fn it_flutters_and_breaks_until_its_nose_is_leaded() {
    let calm = blown(Leaded::Bare, 40.0);
    assert!(calm.sway() < 0.1 && !calm.broken(), "{}", calm.sway());
    let swings = blown(Leaded::Bare, 45.0);
    assert!(swings.sway() > 0.4 && swings.sway() < 1.2 && !swings.broken(), "{}", swings.sway());
    let breaks = blown(Leaded::Bare, 55.0);
    assert!(breaks.broken() && breaks.tip().is_none());
    let leaded = blown(Leaded::Nose, 60.0);
    assert!(leaded.sway() < 0.3 && !leaded.broken(), "{}", leaded.sway());
}

/// The leaded wing breaks at 40 m/s with an aileron left free on its hinge; one with lead ahead of that stands there, and one held by its cable at 60.
#[test]
fn a_free_aileron_sets_it_going_and_its_lead_or_its_cable_stops_it() {
    assert!(blown(Leaded::Loose, 40.0).broken());
    for (leaded, speed, most) in [(Leaded::Both, 40.0, 0.12), (Leaded::Held, 60.0, 0.4)] {
        let wing = blown(leaded, speed);
        assert!(wing.sway() < most && !wing.broken(), "{leaded:?}: {}", wing.sway());
    }
}
