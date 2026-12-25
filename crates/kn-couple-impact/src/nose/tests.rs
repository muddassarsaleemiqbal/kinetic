//! A 1500 kg car's front on a post, in its middle, before a rail and outside them.

use kn_impact::{RateLaw, Tube};
use kn_math::DVec3;
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals};

use super::{Built, Nose, Post};
use crate::Stage;

fn stage((side, wall): (f64, f64), length: f64, peak: f64) -> Stage {
    let tube = Tube::Box { a: Meters::new(side / 1e3), b: Meters::new(side / 1e3), wall: Meters::new(wall / 1e3) };
    Stage { peak, ..Stage::new(tube, Meters::new(length), Pascals::new(297.5e6)) }
}

fn built() -> Built {
    Built {
        tip: DVec3::X * 2.7,
        half: 0.85,
        apart: 0.5,
        rail: vec![stage((80.0, 2.0), 0.4, Stage::BEADED), stage((100.0, 3.0), 0.7, Stage::PLAIN)],
        bumper: 13e3,
        engine: (0.55, 0.35),
        wheel: 0.6,
    }
}

/// The front after a crash at `speed`, m/s, into a post `s` m off its middle, with the energy it came with and has left, J, and how far
/// it has turned, rad.
fn crash(s: f64, speed: f64) -> (Nose, [f64; 2], f64) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let size = DVec3::new(4.2, 1.4, 1.6);
    let material = Material { density: KilogramsPerCubicMeter::new(1500.0 / (4.2 * 1.4 * 1.6)), ..Material::STEEL };
    let shape = Shape::cuboid(size);
    let mass = MassProperties::of(&shape, &material);
    let mut desc = BodyDesc::dynamic(shape, material, Pose::at(DVec3::ZERO));
    desc.velocity = DVec3::X * speed;
    let car = world.add_body(&desc).unwrap();
    let post = Post { at: DVec3::new(2.7 + 0.5, 0.0, s), radius: 0.15 };
    let mut nose = Nose::new(car, built(), RateLaw::MILD_STEEL);
    let energy = |world: &World| {
        let (v, w) = world.velocity(car).unwrap();
        0.5 * mass.mass.value() * v.length_squared() + 0.5 * mass.inertia[1].value() * w.y * w.y
    };
    let start = energy(&world);
    for _ in 0..240 {
        nose.prepare(&mut world, &post).unwrap();
        world.step();
        nose.account(&world, &post);
    }
    let ahead = world.pose(car).unwrap().rotation * DVec3::X;
    (nose, [start, energy(&world)], libm::atan2(ahead.z, ahead.x))
}

/// In its middle, at 30 km/h: the two crash boxes fold at 2 × 53 kN and more for their speed, less than the bumper's `4 M / a` = 104 kN only
/// while they are slow; the work is all accounted for and the car does not turn.
#[test]
fn a_post_in_the_middle_stops_it_straight() {
    let (nose, [start, end], turned) = crash(0.0, 30.0 / 3.6);
    assert!(turned.abs() < 1e-9 && end < 1e-3 * start, "{turned} {end}");
    let took = nose.crush_work + nose.stop_work;
    assert!((took / start - 1.0).abs() < 0.01, "{took} of {start}");
    assert!(nose.stop_work < 1.0 && (0.3..0.55).contains(&nose.crushed), "{nose:?}");
}

/// At 50 km/h it comes in as far as the engine, which stops the rest dead: what a pole does and a wall does not.
#[test]
fn faster_it_reaches_the_engine() {
    let (nose, [start, _], _) = crash(0.0, 50.0 / 3.6);
    assert!((nose.crushed - 0.55).abs() < 1e-3 && nose.stop_work > 0.2 * start, "{nose:?}");
}

/// Before a rail only that rail folds, and the car turns round the post: towards the side it was struck on.
#[test]
fn before_a_rail_one_folds_and_it_turns() {
    let (nose, [start, end], turned) = crash(0.45, 30.0 / 3.6);
    assert!((nose.folded / nose.crushed - 1.0).abs() < 0.01 && (0.3..0.5).contains(&nose.crushed), "{nose:?}");
    // The post pushes the car's right side back: its nose swings right, towards +z.
    assert!(turned > 0.2, "{turned}");
    let took = nose.crush_work + nose.stop_work;
    assert!(took < 0.98 * start && took + end < 1.01 * start && took + end > 0.85 * start, "{took} {end} of {start}");
}

/// Outside the rails the bumper's end bears `M / (s − a)` = 52 kN, nothing folds, and the post goes on to the wheel; past the bumper's end it
/// misses.
#[test]
fn outside_the_rails_little_holds_it() {
    let (nose, ..) = crash(0.75, 50.0 / 3.6);
    assert!(nose.folded <= 0.0 && (0.599..0.62).contains(&nose.crushed), "{nose:?}");
    assert!((nose.gives(0.75, 5.0, 0.0).0 - 52e3).abs() < 1.0);
    let (nose, [start, end], turned) = crash(1.1, 50.0 / 3.6);
    assert!(nose.met.is_none() && (end - start).abs() < 1.0 && turned.abs() < 1e-9);
}

/// 5 cm outside a rail the bumper's end would bear `M / 0.05` = 260 kN, so the rail gives first, by the bumper as a lever on both: at
/// `2 a / (a + s)` = 1 / 1.05 of what it takes right before it.
#[test]
fn a_post_beside_the_rail_meets_the_lever() {
    let nose = Nose::new(crash(0.0, 1.0).0.body, built(), RateLaw::MILD_STEEL);
    let ((before, folds), (beside, still)) = (nose.gives(0.5, 0.0, 0.0), nose.gives(0.55, 0.0, 0.0));
    assert!(folds && still && (beside / before - 1.0 / 1.05).abs() < 1e-12, "{beside} {before}");
}
