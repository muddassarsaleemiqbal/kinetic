//! A load lying on a person's chest: what it presses with, and what they can breathe against it.

use kn_math::DVec3;
use kn_person_body::Segment;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::KilogramsPerCubicMeter;

use super::{stand, standing_with};
use crate::Person;

/// Lays a slab of `mass` kg on the person's chest and runs `seconds`, giving what their torso is squeezed with, N.
fn under(mass: f64, seconds: u32) -> (f64, Person, World) {
    let (mut world, mut person) = standing_with(DVec3::Y, Settings::default());
    stand(&mut world, &mut person, 120);
    // They are out cold, so they go down and lie there.
    person.put_out(60_000);
    for _ in 0..600 {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
    }
    let torso = person.body(Segment::Torso).and_then(|b| world.pose(b)).map(|p| p.position).unwrap_or_default();
    let slab = DVec3::new(0.34, 0.22, 0.34);
    let density = mass / (slab.x * slab.y * slab.z);
    let material = Material { density: KilogramsPerCubicMeter::new(density), ..Material::CONCRETE };
    let at = Pose::at(torso + DVec3::Y * 0.26);
    let _ = world.add_body(&BodyDesc::dynamic(Shape::cuboid(slab), material, at)).expect("a slab");
    for _ in 0..240 * seconds {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
    }
    (person.pressed().value(), person, world)
}

/// A 400 kg slab lying on the chest presses it with the most of its weight, which is past the load that gives a flail
/// chest, so the airway has nothing to draw with and their want of air grows. A 60 kg one is borne: it
/// presses with half a kilonewton, the chest draws a whole breath, and nothing comes of it.
#[test]
fn a_slab_on_the_chest_presses_with_its_weight_and_takes_the_breath() {
    let (heavy, mut person, mut world) = under(400.0, 3);
    assert!((2_550.0..5_000.0).contains(&heavy), "a 400 kg slab presses the chest with {heavy:.0} N");
    assert_eq!(person.airway().breath(), 0.0, "they can still breathe under a flail load");
    // Their want of air grows from the first step under it. How long they last is the airway's own test.
    let spent = person.airway().spent();
    for _ in 0..240 * 10 {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
    }
    assert!(person.airway().spent() > spent + 0.08, "their want of air stood still under a flail load");

    let (light, person, _) = under(60.0, 3);
    assert!((300.0..900.0).contains(&light), "a 60 kg slab presses the chest with {light:.0} N");
    assert_eq!(person.airway().breath(), 1.0, "a 60 kg slab took their breath");
    assert!(!person.airway().out());
}
