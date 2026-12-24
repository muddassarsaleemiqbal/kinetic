//! What rolls is drawn round, and nothing is drawn in the ground's own face.

use kn_math::DVec3;
use kn_physics::Shape;
use kn_stress::seen::Moving;
use kn_stress::terrain::benches::{Bench, Wetness};
use kn_terrain_world::{CELL, CellPos, UNIT};
use kn_units::Meters;

/// A wheel's body has a square box for its solver, 2 r by 2 r by its width. A second in, none that turns about the third is left for the
/// lab to draw as it is: its bench gives a round wheel for it and says that it is clad. (The loader and its truck are `loader`'s to draw.)
#[test]
fn no_wheel_is_drawn_as_its_solvers_box() {
    let mut square = Vec::new();
    let benches = (1..=20).filter_map(Bench::numbered);
    for bench in benches.filter(|b| !matches!(b, Bench::Loading | Bench::Quarry | Bench::Crossed)) {
        let mut site = bench.build(Wetness::Moist);
        for _ in 0..240 {
            site.step();
        }
        let Moving { tracks, clad, .. } = site.moving();
        let world = &site.world;
        let boxes = world.bodies().filter(|b| !clad.contains(b) && !tracks.iter().any(|t| t.sprockets.contains(b)));
        for body in boxes {
            let (Some(Shape::Box { half_extents: h }), Some(pose)) = (world.shape(body), world.pose(body)) else {
                continue;
            };
            let spin = pose.rotation.inverse() * world.velocity(body).unwrap().1;
            let about = [(h.y - h.z, spin.x), (h.z - h.x, spin.y), (h.x - h.y, spin.z)];
            if about.iter().any(|(apart, rate)| apart.abs() < 1e-9 && rate.abs() > 1.0) {
                square.push((bench, body, h, spin));
            }
        }
    }
    assert!(square.is_empty(), "{square:#?}");
}

/// Boards laid with their top level with the ground show through it in stripes, and flicker (§1282). As a bench starts, no box's upper face
/// lies in the ground's own surface over more than a cell's width.
#[test]
fn no_box_lies_with_its_top_in_the_grounds_face() {
    let mut flush = Vec::new();
    for bench in (1..=20).filter_map(Bench::numbered) {
        let site = bench.build(Wetness::Moist);
        let ground = |x: f64, z: f64| {
            let units = site.terrain().world().solid_units(CellPos::under(Meters::new(x), Meters::new(z)));
            f64::from(i32::try_from(units).unwrap()) * UNIT.value()
        };
        let Moving { clad, pieces, panels, .. } = site.moving();
        let world = &site.world;
        let bodies = world.bodies().filter(|b| !clad.contains(b)).filter_map(|b| match world.shape(b)? {
            Shape::Box { half_extents } => Some((2.0 * half_extents, world.pose(b)?)),
            _ => None,
        });
        let laid = pieces.into_iter().map(|(_, size, pose)| (size, pose));
        for (size, pose) in bodies.chain(laid).chain(panels.into_iter().map(|(size, pose, _)| (size, pose))) {
            for (up, a, b) in
                [(DVec3::X, DVec3::Y, DVec3::Z), (DVec3::Y, DVec3::Z, DVec3::X), (DVec3::Z, DVec3::X, DVec3::Y)]
            {
                let up = up * (pose.rotation * up).y.signum();
                if (pose.rotation * up).y < LEVEL {
                    continue;
                }
                let at = |i: i32, j: i32| {
                    let over = [i, j].map(|k| (f64::from(k) + 0.5) / f64::from(SPOTS) - 0.5);
                    pose.transform_point(size * (0.5 * up + over[0] * a + over[1] * b))
                };
                let spots = (0..SPOTS).flat_map(|i| (0..SPOTS).map(move |j| (i, j))).map(|(i, j)| at(i, j));
                let lying = spots.filter(|p| (p.y - ground(p.x, p.z)).abs() < CLOSE).count();
                let share = f64::from(u32::try_from(lying).unwrap()) / f64::from(SPOTS * SPOTS);
                if share * (size * a).length() * (size * b).length() > CELL.value() * CELL.value() {
                    flush.push((bench, size, pose.position));
                }
            }
        }
    }
    assert!(flush.is_empty(), "{flush:#?}");
}

/// How near a face lies to the ground to show through it, m, how level it is (the cosine of its lean), and how many places along each side
/// of it are looked at: as the flicker check has them (`kn-look-check`).
const CLOSE: f64 = 5e-4;
const LEVEL: f64 = 0.999_85;
const SPOTS: i32 = 16;
