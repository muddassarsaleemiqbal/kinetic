//! Logs cut up where they lie.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_tree::{Saw, Side, Species, Stem};
use kn_units::Meters;

use super::{Log, Sawing};

/// Ground, and a trestle 0.8 m high at each `x`: two boards that a log lies between.
fn trestles(at: &[f64]) -> World {
    let mut world = World::new(Settings::default());
    let slab = Shape::cuboid(DVec3::new(100.0, 1.0, 100.0));
    world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).unwrap();
    for x in at {
        for side in [-1.0, 1.0] {
            let board = Shape::cuboid(DVec3::new(0.1, 1.2, 0.08));
            let lean = DQuat::from_rotation_x(side * core::f64::consts::FRAC_PI_4);
            let place = Pose::new(DVec3::new(*x, 0.8, side * 0.35), lean);
            world.add_body(&BodyDesc::fixed(board, Material::WOOD, place)).unwrap();
        }
    }
    world
}

/// 8 m of a stout spruce, from 1 m to 9 m of it, laid along `x` from 0 on the trestles.
fn log(world: &mut World) -> Log {
    let stem = Stem::new(Species::Spruce, Meters::new(0.42), Meters::new(30.0));
    let lies = DQuat::from_rotation_z(-core::f64::consts::FRAC_PI_2);
    Log::lay(world, stem, [Meters::new(1.0), Meters::new(9.0)], Pose::new(DVec3::new(-1.0, 1.2, 0.0), lies)).unwrap()
}

/// Settles it, then cuts at `up` by what `side` says of the cut and the time, for no more than a minute: when it parted, s.
fn saws(world: &mut World, up: f64, side: impl Fn(&Sawing) -> Option<Side>) -> (Sawing, Option<f64>) {
    let whole = log(world);
    let mut sawing = Sawing::new(world, whole, Meters::new(up), &Saw::FORESTER).unwrap();
    for _ in 0..480 {
        world.step();
        sawing.after(world, &Saw::FORESTER, None);
    }
    println!("{:.0} N m at the cut, {:.3} m thick", sawing.moment().value(), sawing.kerf.thick.value());
    for n in 0..14_400_u32 {
        world.step();
        let now = side(&sawing);
        if sawing.after(world, &Saw::FORESTER, now) {
            return (sawing, Some(f64::from(n) / 240.0));
        }
    }
    (sawing, None)
}

/// Over trestles at its ends the log sags with `w (L² / 8 − a² / 2)` for the 0.4 m that hang over at each end, 5.7 kN m. From above the bar sticks; a third in from above and on from below it parts,
/// and its two halves fall.
#[test]
fn a_log_over_trestles_wants_two_cuts() {
    let mut world = trestles(&[0.4, 7.6]);
    let (stuck, when) = saws(&mut world, 5.0, |_| Some(Side::Over));
    let left = stuck.kerf.left().value();
    println!("from above: {when:?}, {left:.3} m left, grip {:.0} N, {:?}", stuck.met.grip.value(), stuck.met.rate);
    let by_hand = 0.25 * core::f64::consts::PI * 0.381 * 0.381 * 800.0 * 9.81 * (7.2 * 7.2 / 8.0 - 0.08);
    println!("{:.0} N m, by hand {by_hand:.0}", stuck.moment().value());
    assert!((stuck.moment().value() / by_hand - 1.0).abs() < 0.03);
    assert!(when.is_none() && left > 0.05 && stuck.met.grip.value() > 300.0);

    let mut world = trestles(&[0.4, 7.6]);
    let third = |s: &Sawing| Some(if s.kerf.over < s.kerf.thick / 3.0 { Side::Over } else { Side::Under });
    let (both, when) = saws(&mut world, 5.0, third);
    println!("both: {when:?}, {:.3} m left", both.kerf.left().value());
    assert!(when.is_some() && both.parted());
    for _ in 0..720 {
        world.step();
    }
    let [low, high] = both.sides.map(|l| l.point(&world, Meters::new(5.0)).unwrap());
    println!("the cut's two sides lie at {low:.2} and {high:.2}");
    assert!(low.y < 0.5 && high.y < 0.5);
}

/// A log that hangs 3 m over its trestle opens as it is cut from above, and its end drops.
#[test]
fn an_end_that_hangs_is_cut_from_above() {
    let mut world = trestles(&[0.4, 5.0]);
    let (cut, when) = saws(&mut world, 6.3, |_| Some(Side::Over));
    println!("{when:?}, {:.0} N m, closed {:.4} m", cut.moment().value(), cut.met.closed.value());
    assert!(cut.moment().value() < 0.0 && when.is_some_and(|t| t < 25.0) && cut.met.grip.value() <= 0.0);
    for _ in 0..720 {
        world.step();
    }
    let end = cut.sides[1].point(&world, Meters::new(8.0)).unwrap();
    println!("its end lies at {end:.2}");
    assert!(end.y < 0.5 && cut.sides[0].point(&world, Meters::new(3.0)).unwrap().y > 0.7);
}
