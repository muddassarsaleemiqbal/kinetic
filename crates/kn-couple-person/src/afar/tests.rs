use kn_math::DVec3;
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};

use super::{Afar, Footing, LOOKS};
use crate::rig::Person;

/// A flight of 180 mm stairs of 280 mm treads from `x = 1`, ten of them.
fn stair(x: f64) -> f64 {
    ((x - 1.0) / 0.28).floor().clamp(-1.0, 9.0) * 0.18 + 0.18
}

fn ground(height: f64, on: Option<(BodyId, DVec3)>) -> Footing {
    Footing { height, moves: on.map_or(DVec3::ZERO, |o| o.1), on: on.map(|o| o.0), grip: 0.7 }
}

/// Someone standing at the origin of a world with nothing in it, their feet at height 0, and made one.
fn someone() -> (World, Afar, Layout, DVec3) {
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let person = Person::spawn(&mut world, layout.clone(), Pose::at(DVec3::ZERO), DVec3::Y, 7).unwrap();
    let (centre, _) = person.centre_of_mass(&world);
    let afar = Afar::of(&mut world, &person, None, 7).unwrap();
    assert_eq!(world.bodies().count() - world.bodies().filter(|b| world.pose(*b).is_none()).count(), 1);
    (world, afar, layout, centre)
}

/// They walk up a flight of stairs at the speed asked, their centre at its height over each tread within a stride, and turn whole again where
/// they are, moving as they did.
#[test]
fn someone_far_off_walks_up_stairs_and_is_whole_again() {
    let (mut world, mut afar, layout, centre) = someone();
    let mut lags = 0.0_f64;
    let mut was = 0.0;
    for n in 0..240 * 5 {
        let (at, v) = afar.centre(&world).unwrap();
        let under = ground(stair(at.x + LOOKS * v.x), None);
        afar.go(&mut world, (DVec3::X * 0.8, DVec3::X), &under);
        world.step();
        let (now, v) = afar.centre(&world).unwrap();
        assert!(now.x >= at.x - 1e-9 && now.is_finite());
        if n > 960 {
            assert!((v.x - 0.8).abs() < 0.02, "{v} at {now}");
            lags = lags.max((now.y - centre.y - stair(now.x)).abs());
        }
        was = now.x;
    }
    assert!(was > 3.5 && lags < 0.12, "{was}, {lags} off");
    assert!(!afar.is_shoved());
    let (c, v) = afar.centre(&world).unwrap();
    let whole = afar.made_whole(&mut world, layout, &|x: f64, _: f64| stair(x), 7).unwrap();
    let (c2, v2) = whole.centre_of_mass(&world);
    assert!((c2 - c).length() < 0.1 && (v2 - v).with_y(0.0).length() < 1e-6, "{c} {v}, {c2} {v2}");
}

/// A deck of two tonnes on ice bears their weight and is pushed back by their stride: what the two have together stays.
#[test]
fn a_deck_bears_who_walks_on_it_far_off() {
    let (mut world, mut afar, layout, _) = someone();
    let ice = Material { friction: 0.0, ..Material::CONCRETE };
    let deck = Shape::cuboid(DVec3::new(6.0, 0.2, 3.0));
    let floor = BodyDesc::fixed(Shape::cuboid(DVec3::new(40.0, 1.0, 40.0)), ice, Pose::at(DVec3::Y * -0.8));
    world.add_body(&floor).unwrap();
    let mass = kn_physics::MassProperties {
        mass: kn_units::Kilograms::new(2_000.0),
        inertia: [1_507.0, 7_500.0, 6_007.0].map(kn_units::KilogramMetersSquared::new),
        volume: kn_units::CubicMeters::new(3.6),
    };
    let deck = world.add_body(&BodyDesc::dynamic(deck, ice, Pose::at(DVec3::Y * -0.2)).with_mass(mass)).unwrap();
    for _ in 0..240 * 2 {
        let (pose, v) = (world.pose(deck).unwrap(), world.velocity(deck).unwrap());
        let under = ground(pose.position.y + 0.1, Some((deck, v.0)));
        afar.go(&mut world, (DVec3::X, DVec3::X), &under);
        world.step();
    }
    let person: f64 = layout.segments.iter().map(|s| s.mass.value()).sum();
    let (_, v) = afar.centre(&world).unwrap();
    let (moves, _) = world.velocity(deck).unwrap();
    assert!((v.x - moves.x - 1.0).abs() < 0.03, "{v} on {moves}");
    assert!((v.x * person + moves.x * 2_000.0).abs() < 0.5, "{v} and {moves}");
    assert!(moves.y.abs() < 1e-3 && world.pose(deck).unwrap().position.y.abs() < 0.21);
}

/// A shove that would cost them a step has them made whole; a brush does not.
#[test]
fn a_shove_is_told_and_a_brush_is_not() {
    for (push, tells) in [(15.0, false), (80.0, true)] {
        let (mut world, mut afar, _, _) = someone();
        for n in 0..120 {
            afar.go(&mut world, (DVec3::ZERO, DVec3::X), &ground(0.0, None));
            if n == 60 {
                let at = afar.centre(&world).unwrap().0;
                world.apply_force(afar.body(), DVec3::Z * push * 240.0, at);
            }
            world.step();
            if n > 61 && n < 66 {
                assert_eq!(afar.is_shoved(), tells, "{push} N·s, step {n}");
            }
        }
    }
}

/// What is seen of them stands on the ground, walks with one foot on it, and is as tall as they are.
#[test]
fn the_figure_walks_on_the_ground() {
    let (mut world, mut afar, layout, _) = someone();
    let person_foot = layout.segments[Segment::FootLeft.index()].centre.y;
    let mut apart = 0.0_f64;
    for _ in 0..240 * 3 {
        afar.go(&mut world, (DVec3::X * 1.2, DVec3::X), &ground(0.0, None));
        world.step();
        let all = afar.figure(&world, &layout, 0.0, false).unwrap();
        let y = |s: Segment| all[s.index()].1.position.y;
        let x = |s: Segment| all[s.index()].1.position.x;
        let low = y(Segment::FootLeft).min(y(Segment::FootRight));
        assert!((low - person_foot).abs() < 0.01, "{low} for {person_foot}");
        assert!(y(Segment::HeadNeck) > 1.5 && y(Segment::HeadNeck) < 1.75, "{}", y(Segment::HeadNeck));
        apart = apart.max((x(Segment::FootLeft) - x(Segment::FootRight)).abs());
    }
    assert!((0.45..0.85).contains(&apart), "strides of {apart}");
}
