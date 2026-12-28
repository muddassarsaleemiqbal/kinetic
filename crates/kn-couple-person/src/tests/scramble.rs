//! Scrambling up a slope on hands and feet.

use kn_math::{DQuat, DVec3};
use kn_person_balance::fall::State;
use kn_person_body::Joint;
use kn_physics::{BodyDesc, Material, Pose, Shape, World};

use super::{stand, standing_on};
use crate::Person;

/// Steps a second.
const HZ: u32 = 240;

/// A person before a slope of `steep` degrees and `grip`, `far` m level of it before level ground, and its height.
fn before(steep: f64, grip: f64, far: f64) -> (World, Person, impl Fn(f64, f64) -> f64) {
    let steep = steep.to_radians();
    let (mut world, mut person) = standing_on(DVec3::Y);
    let ankles = person.ankles(&world).expect("ankles");
    let lift = person.layout().joint(Joint::AnkleLeft).map_or(0.0, |j| j.anchor.y);
    let foot = DVec3::new(ankles.x + 0.30, ankles.y - lift, 0.0);
    let along = DVec3::new(steep.cos(), steep.sin(), 0.0);
    let normal = DVec3::new(-steep.sin(), steep.cos(), 0.0);
    let made = Material { friction: grip, ..Material::CONCRETE };
    let long = far / steep.cos();
    let slab = Shape::cuboid(DVec3::new(long, 1.0, 8.0));
    let middle = foot + along * (0.5 * long) - normal * 0.5;
    world.add_body(&BodyDesc::fixed(slab, made, Pose::new(middle, DQuat::from_rotation_z(steep)))).expect("slope");
    let top = foot + DVec3::new(far, far * steep.tan(), 0.0);
    let level = Shape::cuboid(DVec3::new(10.0, 1.0, 8.0));
    let at = Pose::at(top + DVec3::new(5.0, -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(level, made, at)).expect("top");
    stand(&mut world, &mut person, 60);
    (world, person, move |x: f64, _: f64| foot.y + (x - foot.x).clamp(0.0, far) * steep.tan())
}

/// Scrambles for `seconds` up `steep` degrees; how far up that brought them, m.
fn climbs(steep: f64, grip: f64, seconds: u32) -> f64 {
    let (mut world, mut person, ground) = before(steep, grip, 12.0);
    let from = person.centre_of_mass(&world).0;
    let mut s = person.scramble(&world, DVec3::X, &ground).expect("a scramble");
    for k in 0..seconds * HZ {
        let posture = person.scrambling_posture(&world, &mut s, &ground);
        person.hold(&mut world, &posture);
        world.step();
        assert!(!person.has_tipped(&world, &s), "tipped over at {} s", f64::from(k) / f64::from(HZ));
    }
    let to = person.centre_of_mass(&world).0;
    // Over what is under them now, less what they stood over it with: they are bent down.
    let up = ground(to.x, 0.0) - ground(from.x, 0.0);
    let over = to.y - ground(to.x, 0.0);
    assert!(over > 0.25 && over < 0.8, "on hands and feet, {over} m over the slope");
    up
}

#[test]
fn hands_and_feet_go_up_twenty_five_degrees() {
    let up = climbs(25.0, 1.0, 24);
    assert!(up > 0.8, "{up} m up in 24 s");
}

#[test]
fn hands_and_feet_go_up_thirty_three_degrees_on_rough_rock() {
    let up = climbs(33.0, 1.5, 24);
    assert!(up > 0.8, "{up} m up in 24 s");
}

/// Over the top of 20° they lie down on the level and get up, at the second try if the first roll fails (§1505). Told to stay on the way,
/// they stay. A tenth come down on their belly on the edge, where they once went on with hands and feet in the air for good: they get up
/// from there. 47 of 48 places to start from end with them standing within a minute; of these four one may not.
#[test]
fn over_the_top_they_stand_up() {
    let up = [1.375, 1.42, 1.5, 1.57].map(|far| {
        let (mut world, mut person, ground) = before(20.0, 0.9, far);
        let mut s = person.scramble(&world, DVec3::X, &ground).expect("a scramble");
        let mut over = false;
        let mut stayed = DVec3::ZERO;
        let mut still = 0;
        for k in 0..60 * HZ {
            s.goes = !(6 * HZ..9 * HZ).contains(&k);
            if k == 8 * HZ {
                stayed = person.centre_of_mass(&world).0;
            }
            if k == 9 * HZ {
                let moved = (person.centre_of_mass(&world).0 - stayed).length();
                assert!(moved < 0.05, "{moved} m in a second of staying");
            }
            if !over && (person.is_over(&s, &ground) || person.has_tipped(&world, &s)) {
                over = true;
                person.gets_up_again();
            }
            let posture = if over {
                person.balance_posture(&world, DVec3::X)
            } else {
                person.scrambling_posture(&world, &mut s, &ground)
            };
            person.hold(&mut world, &posture);
            world.step();
            let (com, v) = person.centre_of_mass(&world);
            let high = com.y - ground(com.x, 0.0);
            let stands = over && person.fall_state() == State::Standing && high > 0.9 && v.length() < 0.05;
            still = if stands { still + 1 } else { 0 };
            if still > HZ {
                break;
            }
        }
        println!("{far} m: over {over}, {:?}, still for {still} steps", person.fall_state());
        still > HZ
    });
    assert!(up.iter().filter(|up| **up).count() >= 3, "{up:?}");
}

/// Over an edge `far` m up `steep` degrees, without tipping over.
fn over_the_edge(steep: f64, far: f64) {
    let (mut world, mut person, ground) = before(steep, 0.9, far);
    let mut s = person.scramble(&world, DVec3::X, &ground).expect("a scramble");
    let mut k = 0;
    while !person.is_over(&s, &ground) {
        let t = f64::from(k) / f64::from(HZ);
        assert!(!person.has_tipped(&world, &s) && t < 40.0, "{steep}°, {far} m: at {t} s");
        let posture = person.scrambling_posture(&world, &mut s, &ground);
        person.hold(&mut world, &posture);
        world.step();
        k += 1;
    }
}

/// Over edges at the end of 12° to 18°, wherever in their stride they come to them, none tips over.
#[test]
fn over_the_edge_nobody_tips() {
    std::thread::scope(|all| {
        for (steep, far) in [(12.0, 1.5), (12.0, 2.6), (15.0, 2.2), (18.0, 1.5), (18.0, 2.0)] {
            all.spawn(move || over_the_edge(steep, far));
        }
    });
}
