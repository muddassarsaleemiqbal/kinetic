use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::Seconds;

use super::{Pace, guards_meet};

/// A machine at 60 Hz steps on one tick in four, its own; asked to catch up between them it takes just the ticks it is
/// behind, and at 240 Hz again it takes one step a tick.
#[test]
fn a_pace_steps_on_its_own_ticks_and_catches_up() {
    let mut p = Pace::new(7, 100);
    p.every(4);
    let ticks = |p: &mut Pace, from: u64, to: u64| -> Vec<(u64, f64)> {
        (from..=to).filter_map(|t| p.due(t).map(|h| (t, h.value() * 240.0))).collect()
    };
    assert_eq!(ticks(&mut p, 101, 111), [(103, 3.0), (107, 4.0), (111, 4.0)]);
    assert_eq!(p.catch_up(113), Some(Seconds::new(2.0 / 240.0)));
    assert_eq!((p.catch_up(113), p.at()), (None, 113));
    p.every(1);
    assert_eq!(ticks(&mut p, 114, 116), [(114, 1.0), (115, 1.0), (116, 1.0)]);
}

/// Two steel boxes in free flight, 3 t at 10 m/s behind 1 t at 2 m/s and turning, the one stepped at 240 Hz and the other
/// at 30 Hz in a world of its own until their guards meet, half a second and more before they do: joined there, they
/// strike and part as two stepped at 240 Hz throughout, to 1e-9, and their momentum stays to 1e-10 of itself.
#[test]
fn a_slow_box_struck_by_a_fast_one_leaves_as_if_stepped_with_it() {
    let boxed = |side: f64, x: f64, v: f64, w: f64| {
        let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let mut desc = BodyDesc::dynamic(
            Shape::cuboid(DVec3::splat(side)),
            Material::STEEL,
            Pose::new(DVec3::X * x, DQuat::IDENTITY),
        );
        (desc.velocity, desc.angular_velocity) = (DVec3::X * v, DVec3::Y * w);
        let b = world.add_body(&desc).unwrap();
        (world, b)
    };
    let runs = [1, 8].map(|every| {
        let (mut fast, a) = boxed(0.72, 0.0, 10.0, 0.0);
        let (mut slow, b) = boxed(0.5, 8.0, 2.0, 0.3);
        let mut pace = Pace::new(3, 0);
        pace.every(every);
        let mut now = 0;
        while !guards_meet(&fast, &slow) {
            now += 1;
            fast.step();
            if let Some(h) = pace.due(now) {
                assert!(slow.set_step(h));
                slow.step();
            }
            assert!(now < 1_000);
        }
        if let Some(h) = pace.catch_up(now) {
            slow.set_step(h);
            slow.step();
        }
        for w in [&mut fast, &mut slow] {
            w.set_step(Seconds::new(1.0 / 240.0));
            w.recount(now);
        }
        let ids = fast.absorb(&slow).unwrap();
        let b = ids.body(b);
        let momentum = |w: &World| {
            [(a, 0.72_f64), (b, 0.5)].iter().map(|&(k, side)| w.velocity(k).unwrap().0 * side.powi(3)).sum::<DVec3>()
        };
        let before = momentum(&fast);
        for _ in now..300 {
            fast.step();
        }
        let left = (momentum(&fast) - before).length() / before.length();
        assert!(left < 1e-10, "{left} of the momentum went");
        assert!((20..150).contains(&now), "met after {now} steps");
        [a, b].map(|k| (fast.pose(k).unwrap().position, fast.velocity(k).unwrap()))
    });
    for (x, y) in runs[0].iter().zip(&runs[1]) {
        assert!((x.1.0 - y.1.0).length() < 1e-9 && (x.1.1 - y.1.1).length() < 1e-9, "{runs:?}");
        assert!((x.0 - y.0).length() < 1e-9, "{runs:?}");
    }
    assert!(runs[0][1].1.0.x > 5.0, "they never met: {runs:?}");
}
