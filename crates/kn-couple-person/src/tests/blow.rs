//! What puts a person out: a stroke of lightning, and a blow to the head.

use kn_math::DVec3;
use kn_person_balance::fall::State;
use kn_person_body::{Segment, SurfacePair};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Amps, KilogramsPerCubicMeter, Meters, MetersPerSecond};
use kn_weather_lightning::{Earth, Harm, Shock, Stroke};

use super::{stand, standing_with};
use crate::Person;

/// Lets `person` balance for `seconds`, and says how high the pelvis stands then, m.
fn wait(world: &mut World, person: &mut Person, seconds: u32) -> f64 {
    for _ in 0..240 * seconds {
        let posture = person.balance_posture(world, DVec3::X);
        person.hold(world, &posture);
        world.step();
    }
    let pelvis = person.body(Segment::Pelvis).and_then(|b| world.pose(b));
    pelvis.map_or(f64::NAN, |p| p.position.y)
}

/// A 30 kA stroke into moist ground 12 m off drops a standing person's legs: they are down within two seconds, and lie there until the five
/// are over.
#[test]
fn a_stroke_nearby_drops_the_legs() {
    let (mut world, mut person) = standing_with(DVec3::Y, Settings::default());
    stand(&mut world, &mut person, 120);
    let stroke = Stroke { peak: Amps::new(30e3), positive: false };
    let shock = Shock::step(&stroke, Earth::Moist, Meters::new(12.0));
    assert_eq!(shock.harm(), Harm::Falls);
    person.shocked(&shock);
    let down = wait(&mut world, &mut person, 2);
    println!("{down:.2} m after 2 s, {:?}, blows {:?}", person.fall_state(), person.blows());
    assert!(down < 0.45 && person.is_out(), "{down}");
    wait(&mut world, &mut person, 2);
    assert!(matches!(person.fall_state(), State::Lying { .. }), "{:?}", person.fall_state());
}

/// A 5 kg block let go 2.8 m over a head comes onto it at 7.4 m/s. On a fixed thing that is a HIC of `4162 (7.4 / 5.4)^2.5` = 9,150; a block about as
/// heavy as the head takes it down by its share, `r^1.75`. 58 g as hard and as fast does no such harm.
#[test]
fn a_brick_on_the_head_puts_a_person_out() {
    for (mass, puts_out) in [(5.0, true), (0.058, false)] {
        let (mut world, mut person) = standing_with(DVec3::Y, Settings::default());
        stand(&mut world, &mut person, 120);
        let head = world.pose(person.body(Segment::HeadNeck).unwrap()).unwrap().position;
        let size = DVec3::new(0.2, 0.06, 0.1);
        let density = KilogramsPerCubicMeter::new(mass / (size.x * size.y * size.z));
        let mut brick = BodyDesc::dynamic(
            Shape::cuboid(size),
            Material { density, ..Material::CONCRETE },
            Pose::at(head + DVec3::Y * 0.3),
        );
        brick.velocity = DVec3::Y * -7.0;
        world.add_body(&brick).unwrap();
        let mut worst = 0.0_f64;
        for _ in 0..60 {
            let posture = person.balance_posture(&world, DVec3::X);
            person.hold(&mut world, &posture);
            world.step();
            let heads = person.blows().iter().filter(|b| b.segment == Segment::HeadNeck);
            worst = heads.map(|b| b.severity.hic15).fold(worst, f64::max);
        }
        let layout = person.layout().segments[Segment::HeadNeck.index()].mass.value();
        let hand = SurfacePair::SteelOrConcrete.severity(MetersPerSecond::new(7.4)).between(layout, mass).hic15;
        println!("{mass} kg on a {layout:.1} kg head: HIC {worst:.0}, {hand:.0} by hand");
        assert_eq!(person.is_out(), puts_out, "{mass}");
    }
}

/// The same block onto the head of one who lies with it on the ground: a head that touches something already is struck all the same
/// (`docs/decisions.md` §1508).
#[test]
fn a_brick_on_a_head_on_the_ground_puts_a_person_out() {
    let (mut world, mut person) = standing_with(DVec3::Y, Settings::default());
    stand(&mut world, &mut person, 120);
    person.put_out(4_000);
    wait(&mut world, &mut person, 3);
    let head = person.body(Segment::HeadNeck).unwrap();
    let (at, mut touches) = (world.pose(head).unwrap().position, Vec::new());
    world.touches(head, &mut touches);
    assert!(!touches.is_empty(), "the head lies on the ground");
    let size = DVec3::splat(0.1);
    let density = KilogramsPerCubicMeter::new(5.0 / (size.x * size.y * size.z));
    let material = Material { density, ..Material::CONCRETE };
    // Over the head, clear of the chest beside it.
    let chest = world.pose(person.body(Segment::Torso).unwrap()).unwrap().position;
    let out = (at - chest).with_y(0.0).normalize();
    let mut brick = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(at + out * 0.06 + DVec3::Y * 0.2));
    brick.velocity = DVec3::Y * -7.0;
    world.add_body(&brick).unwrap();
    let mut worst = 0.0_f64;
    for _ in 0..60 {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
        let heads = person.blows().iter().filter(|b| b.segment == Segment::HeadNeck);
        worst = heads.map(|b| b.severity.hic15).fold(worst, f64::max);
    }
    println!("HIC {worst:.0}");
    // Past the four seconds that they were out for.
    wait(&mut world, &mut person, 3);
    assert!(worst > 1_000.0 && person.is_out(), "{worst}");
}
