//! Jumping in the world (`docs/decisions.md` §1267).

use kn_math::DVec3;
use kn_person_balance::fall::State;
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::MetersPerSecond;

use super::{floor, stand, standing_on};
use crate::Person;

/// What a jump came to.
#[derive(Debug)]
struct Jumped {
    /// How high the centre of mass rose over standing, and how far on it is at the end, m.
    rose: f64,
    went: f64,
    /// The longest time neither foot touched anything, s.
    air: f64,
    /// Whether the fall machine took it for a fall.
    fell: bool,
}

/// Jumps at `up` and `along` m/s along +x, and stands on for 4 s.
fn jump(world: &mut World, person: &mut Person, [up, along]: [f64; 2]) -> Jumped {
    stand(world, person, 240);
    let start = person.centre_of_mass(world).0;
    person.jump(MetersPerSecond::new(up), MetersPerSecond::new(along));
    let (mut top, mut air, mut longest, mut fell) = (f64::NEG_INFINITY, 0_u32, 0, false);
    for _ in 0..240 * 4 {
        let posture = person.balance_posture(world, DVec3::X);
        person.hold(world, &posture);
        world.step();
        top = top.max(person.centre_of_mass(world).0.y);
        let feet = [Segment::FootLeft, Segment::FootRight];
        let down = feet.iter().any(|f| person.ground_under(world, *f).is_some());
        air = if down { 0 } else { air + 1 };
        longest = longest.max(air);
        fell |= matches!(person.fall_state(), State::Falling | State::Lying { .. } | State::GettingUp(_));
    }
    let end = person.centre_of_mass(world).0;
    Jumped { rose: top - start.y, went: end.x - start.x, air: f64::from(longest) / 240.0, fell }
}

/// Off the ground at `v` the body rises `v² / 2g`: 7.3 cm at 1.2 m/s, 11.5 cm at 1.5. And it lands standing.
#[test]
fn jumps_as_high_as_asked() {
    for up in [1.2, 1.5] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        let j = jump(&mut world, &mut person, [up, 0.0]);
        let rise = up * up / (2.0 * 9.806_65);
        assert!((j.rose / rise - 1.0).abs() < 0.12, "{up}: {j:?} against {rise}");
        // Off the ground longer than the rise and fall alone: the legs bend in the air.
        assert!(j.air > 2.0 * up / 9.806_65 - 0.02 && !j.fell && j.went.abs() < 0.2, "{up}: {j:?}");
        assert!(person.fall_state() == State::Standing && !person.is_jumping());
    }
}

/// Twelve jumps on the spot, one every two seconds: each lands standing and rises as high as the first.
#[test]
fn jumps_again_and_again() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let stood = person.centre_of_mass(&world).0.y;
    for n in 0..12 {
        person.jump(MetersPerSecond::new(1.5), MetersPerSecond::ZERO);
        let mut top = 0.0_f64;
        for _ in 0..480 {
            let posture = person.balance_posture(&world, DVec3::X);
            person.hold(&mut world, &posture);
            world.step();
            top = top.max(person.centre_of_mass(&world).0.y - stood);
        }
        let v = person.centre_of_mass(&world).1.length();
        assert!((top - 0.11).abs() < 0.01 && v < 0.05 && person.is_standing(), "{n}: rose {top}, {v} m/s");
    }
}

/// Asked for half a metre, they jump as high as their legs carry, and still land standing.
#[test]
fn jumps_no_higher_than_the_legs_carry() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    let j = jump(&mut world, &mut person, [3.2, 0.0]);
    assert!(j.rose > 0.13 && j.rose < 0.25 && !j.fell, "{j:?}");
}

/// Off a pickup's sill, 0.5 m up, they jump clear of the edge and land standing on the ground.
#[test]
fn jumps_off_a_sill() {
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let mut person = Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), DVec3::Y, 1).unwrap();
    let sole = person.ankles(&world).unwrap() - DVec3::Y * person.sole_plan().ankle.value();
    floor(&mut world, sole - DVec3::Y * 0.5, DVec3::Y);
    // The edge 0.14 m ahead of the ankles, under the toes.
    let sill = Shape::cuboid(DVec3::new(1.0, 0.5, 2.0));
    let at = Pose::at(sole + DVec3::new(0.14 - 0.5, -0.25, 0.0));
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    world.add_body(&BodyDesc::fixed(sill, material, at)).unwrap();
    let j = jump(&mut world, &mut person, [1.5, 0.5]);
    assert!(!j.fell && person.fall_state() == State::Standing, "{j:?}");
    let (c, _) = person.centre_of_mass(&world);
    assert!(j.went > 0.2 && c.y - sole.y < 0.55, "{j:?} {c:?}");
}

/// Balances for `steps`, up to where `until` holds.
fn balances(world: &mut World, person: &mut Person, steps: u32, until: impl Fn(&Person) -> bool) {
    for _ in 0..steps {
        let posture = person.balance_posture(world, DVec3::X);
        person.hold(world, &posture);
        world.step();
        if until(person) {
            return;
        }
    }
}

/// A jump asked for in a walk, or by someone who lies on the ground, is not made up for once they stand; nor does one go on
/// that they fell out of.
#[test]
fn a_jump_asked_for_off_their_feet_is_forgotten() {
    let asks = |person: &mut Person| person.jump(MetersPerSecond::new(1.5), MetersPerSecond::ZERO);
    let (mut world, mut person) = standing_on(DVec3::Y);
    let level = person.ground_height(&world, 0);
    for n in 0..240 * 4 {
        let speed = MetersPerSecond::new(if n < 240 * 3 { 1.2 } else { 0.0 });
        let posture = person.walking_posture(&world, DVec3::X, speed, &|_: f64, _: f64| level);
        person.hold(&mut world, &posture);
        world.step();
        if n == 240 * 2 {
            asks(&mut person);
            assert!(!person.is_jumping());
        }
    }
    let lies = |p: &Person| matches!(p.fall_state(), State::Lying { .. });
    let stands = |p: &Person| p.fall_state() == State::Standing;
    for dips in [false, true] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 120);
        if dips {
            asks(&mut person);
            balances(&mut world, &mut person, 40, |_| false);
            assert!(person.is_jumping());
        }
        person.put_out(2_000);
        balances(&mut world, &mut person, 240 * 4, lies);
        assert!(lies(&person) && !person.is_jumping(), "{dips}");
        asks(&mut person);
        // Up from flat on the ground in 5 s, and out of a dip's fall in 7 to 22 of 64 starts, half of them by 10.
        balances(&mut world, &mut person, 240 * 30, stands);
        assert!(stands(&person) && !person.is_jumping(), "{dips}");
    }
}

/// One whose posture is a walker's jumps too: from a stand at speed nought, and asked to walk meanwhile they walk on once they
/// have landed.
#[test]
fn jumps_between_walks() {
    for speed in [0.0, 1.2] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        let level = person.ground_height(&world, 0);
        let walks = |world: &mut World, person: &mut Person, speed: f64, steps: u32| {
            let start = person.centre_of_mass(world).0;
            let mut top = start.y;
            for _ in 0..steps {
                let speed = MetersPerSecond::new(speed);
                let posture = person.walking_posture(world, DVec3::X, speed, &|_: f64, _: f64| level);
                person.hold(world, &posture);
                world.step();
                top = top.max(person.centre_of_mass(world).0.y);
            }
            (top - start.y, person.centre_of_mass(world).0.x - start.x)
        };
        walks(&mut world, &mut person, 0.0, 240);
        person.jump(MetersPerSecond::new(1.5), MetersPerSecond::ZERO);
        let (rose, went) = walks(&mut world, &mut person, speed, 240 * 6);
        assert!((0.09..0.14).contains(&rose) && !person.is_jumping(), "{speed}: rose {rose}");
        assert!(
            person.fall_state() == State::Standing && (went - 3.6 * speed).abs() < 0.9 * speed + 0.2,
            "{speed}: went {went}"
        );
    }
}
