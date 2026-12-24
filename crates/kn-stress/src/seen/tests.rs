use core::f64::consts::TAU;

use kn_math::DVec3;
use kn_physics::Pose;

use super::build::reach;
use super::{Moving, Piece, Roll};
use crate::terrain::benches::{Bench, Wetness};
use crate::terrain::{Site, TerrainKind};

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

/// Every rod in `seen` stands in its barrel and comes out of it: how many there are.
pub(crate) fn rams(seen: &Moving) -> usize {
    let of = |what| move |p: &(Piece, DVec3, Pose)| p.0 == what;
    let pairs = seen.pieces.windows(2).filter(|w| of(Piece::Barrel)(&w[0]) && of(Piece::Plunger)(&w[1]));
    pairs
        .map(|w| {
            let ((_, barrel, a), (_, rod, b)) = (w[0], w[1]);
            let along = a.rotation * DVec3::X;
            let (foot, eye) = (a.position - along * (0.5 * barrel.x), b.position + along * (0.5 * rod.x));
            let long = (eye - foot).dot(along);
            assert!(long > barrel.x && long < reach(barrel.x / 0.94), "a ram {long} m long, its barrel {}", barrel.x);
        })
        .count()
}

/// Runs `site` for `seconds` and looks at it five times a second: its rams hold, its parts stay as many, and none is nowhere.
fn holds(mut site: Site, seconds: u32) -> usize {
    let (parts, many) = (site.moving().pieces.len(), rams(&site.moving()));
    for _ in 0..5 * seconds {
        for _ in 0..12 {
            let _ = site.frame();
        }
        let seen = site.moving();
        assert_eq!((seen.pieces.len(), rams(&seen)), (parts, many));
        assert!(seen.pieces.iter().all(|(_, size, at)| size.min_element() > 0.0 && at.position.is_finite()));
    }
    many
}

/// What the benches' tools hang in has a ram for every push the solver gives them, each as long as it must be all through their work: two and
/// two a bucket, the hoppers' gates and one hammer and the tippers' own; one a plate pressed and two a plate drawn; the pads and the trench box; and the rollers.
#[test]
fn a_benchs_tools_hang_in_what_moves_them() {
    let on = |bench: Bench| bench.build(Wetness::Moist);
    assert_eq!(holds(on(Bench::Tipped), 15), 4 * 2 + 3 + 1 + 2);
    assert_eq!(holds(on(Bench::Plates), 9), 8 * 3);
    assert_eq!(holds(on(Bench::Slopes), 18), 2);
    assert_eq!(holds(on(Bench::Lifts), 5), 2 * 2);
    assert_eq!(holds(on(Bench::Gate), 1), 0);
}

/// The scenes' dozers have their blades on two rams, and the tractors and rippers their tools.
#[test]
fn a_scenes_tool_hangs_on_rams() {
    assert_eq!(holds(TerrainKind::Dozer.build(1), 1), 2);
    assert_eq!(holds(TerrainKind::Tillage.build(1), 1), 6 * 2);
}
/// A scene's machines have as many shapes after a while as at first: what moves is moved, and no picture has shapes made for it alone.
#[test]
fn a_scene_makes_no_shapes_as_it_runs() {
    for kind in [TerrainKind::Trench, TerrainKind::Tillage, TerrainKind::Everything] {
        let mut site = kind.build(1);
        let mut shapes: Vec<(Piece, DVec3)> = Vec::new();
        let mut first = 0;
        for frame in 0..16 {
            for _ in 0..4 {
                site.step();
            }
            for (piece, size, _) in site.moving().pieces {
                if !matches!(piece, Piece::Soil(_)) && !shapes.contains(&(piece, size)) {
                    shapes.push((piece, size));
                }
            }
            if frame == 5 {
                first = shapes.len();
            }
        }
        assert!(
            first > 0 && shapes.len() <= first + 2,
            "{kind:?}: {first} shapes and these more: {:?}",
            shapes.get(first..)
        );
    }
}
