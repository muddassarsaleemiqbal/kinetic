//! The person in a world: standing on level ground and on a slope (PER-04 (a)), and pushed (PER-02).

mod belt;
mod blow;
mod button;
mod cab;
mod carry;
mod climb;
mod crouch;
mod crush;
mod deck;
mod fall;
mod hands;
mod haul;
mod ice;
mod jump;
mod lean;
mod leap;
mod mantle;
mod occupant;
mod probe;

mod push;
mod run;
mod stairs;
mod stand;
mod swim;
mod truck;
mod turn;
mod uneven;
mod walk;
mod water;
mod wheel;
mod wind;

use kn_math::DVec3;
use kn_person_body::{Build, Layout};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

use crate::{Person, Posture};

/// A floor of friction 0.7 against a boot (§2.4's dry concrete), its top through `point` with normal `normal`.
pub(crate) fn floor(world: &mut World, point: DVec3, normal: DVec3) {
    floor_across(world, (point, normal), 20.0);
}

/// [`floor`], `across` m each way.
fn floor_across(world: &mut World, (point, normal): (DVec3, DVec3), across: f64) {
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    let rotation = kn_math::DQuat::from_rotation_arc(DVec3::Y, normal);
    let centre = point - normal * 0.5;
    let ground =
        BodyDesc::fixed(Shape::cuboid(DVec3::new(across, 1.0, across)), material, Pose { position: centre, rotation });
    world.add_body(&ground).expect("floor");
}

/// A world with the reference person standing at the origin, facing +x, on ground of normal `normal` through the
/// soles.
pub(crate) fn standing_on(normal: DVec3) -> (World, Person) {
    standing_with(normal, Settings::default())
}

/// [`standing_on`] on ground wide enough to walk on for a while.
pub(crate) fn standing_on_a_plain(normal: DVec3) -> (World, Person) {
    standing_across(normal, Settings::default(), 60.0)
}

/// [`standing_on`] in a world of `settings`.
pub(crate) fn standing_with(normal: DVec3, settings: Settings) -> (World, Person) {
    standing_across(normal, settings, 20.0)
}

fn standing_across(normal: DVec3, settings: Settings, across: f64) -> (World, Person) {
    let mut world = World::new(settings);
    let layout = Layout::standing(Build::REFERENCE);
    let person =
        Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), normal, 1).unwrap_or_else(|e| panic!("spawn: {e:?}"));
    let ankles = person.ankles(&world).expect("ankles");
    let lift = layout_ankle(&person);
    floor_across(&mut world, (ankles - normal.normalize() * lift, normal.normalize()), across);
    (world, person)
}

fn layout_ankle(person: &Person) -> f64 {
    person.layout().joint(kn_person_body::Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y)
}

/// Steps `world` `n` times holding `person` standing.
pub(crate) fn stand(world: &mut World, person: &mut Person, n: u32) {
    for _ in 0..n {
        let posture: Posture = person.standing_posture(world, DVec3::X);
        person.hold(world, &posture);
        world.step();
    }
}
mod door;
mod scramble;
mod seat;
mod slide;
