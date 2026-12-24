//! Walking on ice and on slippery floors (§966).

use kn_math::DVec3;
use kn_person_balance::fall::State;
use kn_person_body::{Build, Joint, Layout};
use kn_person_motion::gait::plan::Ground;
use kn_physics::{BodyDesc, BodyId, Film, Material, Pose, Settings, Shape, World};
use kn_units::MetersPerSecond;

use crate::Person;

/// Where the ice lies along the way, m.
const ICE: [f64; 2] = [1.5, 4.0];

/// Dry level ground with ice across the way, which the walker sees or does not.
struct Patch {
    height: f64,
    seen: bool,
}

impl Ground for Patch {
    fn height(&self, _: f64, _: f64) -> f64 {
        self.height
    }

    fn grip(&self, x: f64, _: f64) -> Option<f64> {
        (self.seen && (ICE[0]..ICE[1]).contains(&x)).then_some(0.1)
    }
}

/// Someone standing at the origin on level slabs of these stretches along +x; the slabs, and the ground's height.
fn standing(stretches: &[[f64; 2]], friction: f64) -> (World, Person, Vec<BodyId>, f64) {
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let person = Person::spawn(&mut world, layout, Pose::IDENTITY, DVec3::Y, 1).expect("person");
    let sole = person.layout().joint(Joint::AnkleLeft).expect("ankle").anchor.y;
    let height = person.ankles(&world).expect("ankles").y - sole;
    let slabs = stretches.iter().map(|[a, b]| {
        let shape = Shape::cuboid(DVec3::new(b - a, 1.0, 20.0));
        let at = Pose::at(DVec3::new(0.5 * (a + b), height - 0.5, 0.0));
        world.add_body(&BodyDesc::fixed(shape, Material { friction, ..Material::CONCRETE }, at)).expect("slab")
    });
    let slabs = slabs.collect();
    (world, person, slabs, height)
}

/// Walks them at `speed` along +x for `seconds`, or until they have come `far`; how far they came, and whether they fell.
fn walks(
    (world, person): (&mut World, &mut Person),
    ground: &impl Ground,
    speed: f64,
    (seconds, far): (f64, f64),
) -> (f64, bool) {
    let dt = world.settings().step.value();
    let mut t = 0.0;
    while t < seconds {
        let speed = MetersPerSecond::new(if t < 1.5 { 0.0 } else { speed });
        let posture = person.walking_posture(world, DVec3::X, speed, ground);
        person.hold(world, &posture);
        world.step();
        t += dt;
        let c = person.centre_of_mass(world).0;
        if person.fall_state() != State::Standing || c.y - ground.height(c.x, c.z) < 0.65 {
            return (c.x, true);
        }
        if c.x > far {
            break;
        }
    }
    (person.centre_of_mass(world).0.x, false)
}

/// Whoever sees ice across the way walks up to it, goes over it a careful step at a time and walks on beyond it.
#[test]
fn crosses_ice_they_see() {
    for speed in [0.5, 0.8, 1.2] {
        let (mut world, mut person, slabs, height) = standing(&[[-6.0, ICE[0]], ICE, [ICE[1], 20.0]], 0.7);
        assert!(world.set_film(slabs[1], Film::ICED));
        let (far, fell) = walks((&mut world, &mut person), &Patch { height, seen: true }, speed, (24.0, 6.0));
        assert!(!fell && far > 6.0, "at {speed} m/s: {far} m, fell: {fell}");
    }
}

/// Ice nobody sees takes the feet of one who walks onto it.
#[test]
fn slips_on_ice_they_do_not_see() {
    let (mut world, mut person, slabs, height) = standing(&[[-6.0, ICE[0]], ICE, [ICE[1], 20.0]], 0.7);
    assert!(world.set_film(slabs[1], Film::ICED));
    let (far, fell) = walks((&mut world, &mut person), &Patch { height, seen: false }, 1.2, (10.0, 6.0));
    assert!(fell && far > ICE[0] - 0.5, "{far} m, fell: {fell}");
}

/// They feel how a floor holds them, and on ice go at a third of a metre a second whatever is asked.
#[test]
fn goes_carefully_on_ice() {
    let (mut world, mut person, slabs, height) = standing(&[[-6.0, 20.0]], 0.7);
    assert_eq!(person.grip().to_bits(), 0.7_f64.to_bits());
    assert!(world.set_film(slabs[0], Film::ICED));
    let (far, fell) = walks((&mut world, &mut person), &|_: f64, _: f64| height, 1.0, (11.5, 9.0));
    assert!((person.grip() - 0.1).abs() < 1e-9, "{}", person.grip());
    assert!(!fell && (2.5..5.0).contains(&far), "{far} m in 10 s, fell: {fell}");
}

/// On a floor that holds less than half of what a dry one does they walk slower, with quick short steps, and stay up.
#[test]
fn takes_short_steps_on_a_slippery_floor() {
    for speed in [0.5, 1.2] {
        // The pair's is the root of the product of the boot's 0.7 and the floor's.
        let (mut world, mut person, _, height) = standing(&[[-6.0, 20.0]], 0.3 * 0.3 / 0.7);
        let (far, fell) = walks((&mut world, &mut person), &|_: f64, _: f64| height, speed, (13.5, 20.0));
        assert!((person.grip() - 0.3).abs() < 1e-9, "{}", person.grip());
        assert!(!fell && far > 4.0 && far < 8.0, "at {speed} m/s: {far} m in 12 s, fell: {fell}");
    }
}
