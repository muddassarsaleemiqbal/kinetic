use core::f64::consts::TAU;

use kn_math::DVec3;
use kn_physics::Pose;

use super::Roll;
use crate::terrain::TerrainKind;

/// A wheel rolling ahead turns as one on the ground does: its lowest point stands still.
#[test]
fn a_wheel_rolls_on_the_ground_it_goes_over() {
    let (radius, speed) = (0.4, 12.0);
    let wheel = Roll::new([radius, 0.25], Pose::at(DVec3::Y * radius), (0.0, speed / radius));
    let lowest = DVec3::NEG_Y * radius;
    assert!((DVec3::X * speed + wheel.spin.cross(lowest)).length() < 1e-9);
    // Its axle is its own `x`, and it stays there as it turns.
    let later = Roll::new([radius, 0.25], Pose::at(DVec3::Y * radius), (0.25 * TAU, 0.0));
    assert!((later.place.rotation * DVec3::X - DVec3::NEG_Z).length() < 1e-12);
    assert!((wheel.place.rotation.angle_between(later.place.rotation) - 0.25 * TAU).abs() < 1e-9);
}

/// The machines of `kind`'s scene after `warm` frames: how many wheels go round, each by its own spin over a frame, and how far each
/// crawler's two tracks ran, m, with how far its hull went.
fn moving(kind: TerrainKind, warm: u32) -> (usize, Vec<([f64; 2], f64)>) {
    let mut site = kind.build(1);
    for _ in 0..warm {
        let _ = site.frame();
    }
    let before = site.moving();
    let at = |site: &crate::terrain::Site, hull| site.world.pose(hull).expect("a hull").position;
    let from: Vec<DVec3> = before.tracks.iter().map(|t| at(&site, t.hull)).collect();
    let _ = site.frame();
    let after = site.moving();
    let mut rolling = 0;
    for (a, b) in before.wheels.iter().zip(&after.wheels) {
        let went = a.place.rotation.angle_between(b.place.rotation);
        let spin = b.spin.length() / 60.0;
        assert!((went - spin).abs() < 0.05 * spin + 0.02, "{kind:?}: a wheel turned {went} rad at {spin} a frame");
        rolling += usize::from(went > 1e-3);
    }
    let ran = |k: usize| -> [f64; 2] {
        let (a, b) = (&before.tracks[k], &after.tracks[k]);
        core::array::from_fn(|side| (a.turned[side] - b.turned[side]) * a.radius)
    };
    let tracks = (0..before.tracks.len()).map(|k| (ran(k), at(&site, after.tracks[k].hull).distance(from[k])));
    (rolling, tracks.collect())
}

/// The machines of the terrain's scenes that stand on rows alone roll on their wheels and go on their tracks: a dozer at 1 m/s and more
/// runs its shoes round as far as it goes.
#[test]
fn a_machine_on_rows_goes_on_wheels_and_tracks() {
    let (_, dozers) = moving(TerrainKind::Dozer, 60);
    assert_eq!(dozers.len(), 1);
    for ([left, right], went) in dozers {
        assert!(went > 0.005 && (left - went).abs() < 0.1 * went && (right - went).abs() < 0.1 * went, "{left} {went}");
    }
    let (wheels, rippers) = moving(TerrainKind::Tillage, 150);
    assert_eq!((wheels, rippers.len()), (16, 2));
    assert!(
        rippers.iter().all(|([left, right], went)| (0.5 * (left + right) - went).abs() < 0.1 * went),
        "{rippers:?}"
    );
    let (wheels, _) = moving(TerrainKind::Streaming, 5);
    assert_eq!(wheels, 40);
}
