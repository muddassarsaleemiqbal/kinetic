//! Sliding down a slope sitting.

use kn_math::{DQuat, DVec3};
use kn_person_balance::fall::State;
use kn_person_body::{Build, Layout};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

use crate::Person;
use crate::slide::Slide;

/// Steps a second.
const HZ: u32 = 240;

/// The person facing down a slope of `steep` rad and `grip`, `far` m of it before level ground.
fn over(steep: f64, grip: f64, far: f64) -> (World, Person) {
    let mut world = World::new(Settings::default());
    let normal = DVec3::new(steep.sin(), steep.cos(), 0.0);
    let person = Person::spawn(&mut world, Layout::standing(Build::REFERENCE), Pose::at(DVec3::ZERO), normal, 1)
        .expect("person");
    let lift = person.layout().joint(kn_person_body::Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
    let sole = person.ankles(&world).expect("ankles") - normal * lift;
    let made = Material { friction: grip, ..Material::CONCRETE };
    let along = DVec3::new(steep.cos(), -steep.sin(), 0.0);
    let turned = DQuat::from_rotation_z(-steep);
    let long = far + 5.0;
    let slab = Shape::cuboid(DVec3::new(long, 1.0, 8.0));
    world
        .add_body(&BodyDesc::fixed(slab, made, Pose::new(sole + along * (0.5 * long - 5.0) - normal * 0.5, turned)))
        .expect("slope");
    let foot = sole + along * far;
    world
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::new(30.0, 1.0, 8.0)),
            made,
            Pose::at(foot + DVec3::new(14.8, -0.5, 0.0)),
        ))
        .expect("level");
    (world, person)
}

/// Slides for `halves` half seconds; the speed.
fn slides(world: &mut World, person: &mut Person, slide: &mut Slide, steep: f64, halves: u32) -> f64 {
    for _ in 0..halves * HZ / 2 {
        let posture = person.sliding_posture(world, slide, (steep, DVec3::X));
        person.hold(world, &posture);
        world.step();
    }
    person.centre_of_mass(world).1.length()
}

/// Seat, boots and hands rub: `g (sin θ − μ cos θ)`, with a friction between the clothes' on the slope and the boots'.
#[test]
fn friction_alone_slows_a_slide_and_they_get_up_at_the_bottom() {
    let (steep, grip) = (38.0_f64.to_radians(), 0.45);
    let (mut world, mut person) = over(steep, grip, 8.0);
    let mut slide = Slide::default();
    let early = slides(&mut world, &mut person, &mut slide, steep, 2);
    let late = slides(&mut world, &mut person, &mut slide, steep, 2);
    let rubs = |own: f64| 9.81 * (steep.sin() - (own * grip).sqrt() * steep.cos());
    let (clothes, boots) = (rubs(crate::CLOTHED.friction), rubs(crate::BOOT.friction));
    let gained = late - early;
    assert!(gained > 0.97 * boots && gained < 1.03 * clothes, "{gained} m/s², boots {boots}, clothes {clothes}");
    // Down to the level, to rest on it, and up again.
    for _ in 0..8 {
        slides(&mut world, &mut person, &mut slide, 0.0, 1);
    }
    assert!(person.centre_of_mass(&world).1.length() < 0.1, "at rest on the level");
    person.gets_up_again();
    // It may take more than one try, on ground this slippery.
    let mut up = false;
    for _ in 0..40 * HZ {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
        up = person.fall_state() == State::Standing;
        if up {
            break;
        }
    }
    let high = person.centre_of_mass(&world).0.y - person.ankles(&world).expect("ankles").y;
    assert!(up && high > 0.7, "up again: {up}, the centre of mass {high} m over the ankles");
}

/// On a slope that their clothes hold on, whoever sits down stays.
#[test]
fn a_slope_within_friction_holds_them() {
    let steep = 20.0_f64.to_radians();
    let (mut world, mut person) = over(steep, 0.9, 8.0);
    let mut slide = Slide::default();
    slides(&mut world, &mut person, &mut slide, steep, 3);
    let at = person.centre_of_mass(&world).0;
    slides(&mut world, &mut person, &mut slide, steep, 4);
    let on = (person.centre_of_mass(&world).0 - at).length();
    assert!(on < 0.02, "{on} m in two seconds");
}
