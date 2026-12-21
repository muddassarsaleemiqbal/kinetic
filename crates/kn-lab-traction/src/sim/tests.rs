//! What the keys do to the bench, that a frame steps it, and that what is drawn stands where it should.

use kn_stress::traction::bench::flat::Specimen;

use super::{Act, Kind, Lab, Monster, Rig};
use crate::{ground, props, rails};

#[test]
fn bench_one_takes_its_keys_and_draws_the_same_things_whatever_it_shows() {
    let mut lab = Lab::new();
    let count = |lab: &Lab| match &lab.rig {
        Rig::Tyre(rig) => props::props(rig).len(),
        _ => 0,
    };
    let drawn = count(&lab);
    assert!(drawn > 0);
    for act in [Act::Ground, Act::Sweep, Act::More, Act::Deflate, Act::Wear, Act::Puncture, Act::Ground, Act::Ground] {
        assert!(!lab.act(act));
        for _ in 0..30 {
            lab.frame();
        }
        assert_eq!(count(&lab), drawn, "{act:?}");
    }
    let Rig::Tyre(rig) = &lab.rig else { unreachable!() };
    assert!(rig.reading().mud.is_some());
    assert!(lab.act(Act::Next));
    lab.build();
    assert_eq!(lab.tyre.0, Specimen::Truck);
    assert!(lab.frames.is_empty() && !lab.act(Act::Bench(3)));
}

#[test]
fn bench_six_steps_through_its_scenes_and_sizes() {
    let mut lab = Lab::new();
    assert!(lab.act(Act::Bench(6)));
    lab.build();
    assert!(!lab.act(Act::Less));
    assert!(lab.act(Act::More) && lab.act(Act::Less));
    for kind in [Kind::Crawlers, Kind::Train, Kind::Plough] {
        assert_eq!(lab.scene, (kind, 0));
        lab.build();
        lab.frame();
        assert_eq!(lab.frames.len(), 1);
        assert!(lab.rig.subject().is_some());
        assert!(!lab.rig.views().is_empty());
        assert!(lab.act(Act::Next));
    }
    assert_eq!(lab.scene.0, Kind::Crawlers);
}

#[test]
fn the_trains_rails_lie_under_its_wheels() {
    let Some(Monster::Train(train)) = Monster::new(Kind::Train, 0) else { unreachable!() };
    let strips = rails::strips(train.network());
    // An approach, six turnouts of two routes and a run-out, each two rails and a bed.
    assert_eq!(strips.len(), 14 * 3);
    // Standard gauge between the rail heads' inner faces, at the track's height.
    let (_, points, triangles) = strips.first().unwrap();
    assert!((f64::from(points[0][2]).abs() - 0.7175).abs() < 1e-6 && points[0][1].abs() < 1e-6);
    assert!(triangles.iter().all(|i| usize::try_from(*i).unwrap() < points.len()));
}

#[test]
fn the_ground_is_drawn_round_the_machines_or_round_the_camera_when_they_spread() {
    let (west, north, quad) = ground::square(&[[10.0, 0.0], [20.0, 4.0]], [0.0, 0.0]);
    assert!((west + 80.0 * quad - 15.0).abs() < 1e-9 && (north + 80.0 * quad - 2.0).abs() < 1e-9);
    let (west, _, quad) = ground::square(&[[0.0, 0.0], [900.0, 0.0]], [400.0, 0.0]);
    assert!((west + 80.0 * quad - 400.0).abs() < 1e-9 && (160.0 * quad - 160.0).abs() < 1e-9);
}
