//! Bodies knocked off their paths between two searches, looked for again on their own (`kn-contact`, `broad/strayed.rs`, §1614).

use kn_math::DVec3;
use kn_units::Meters;

use super::ground;
use crate::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};

/// Steel balls of 5 mm that fly side by side along x at 12 m/s, 40 mm one behind the other, and a dozen more that fly along with them far to the side, with contacts found
/// once in four steps.
fn flight(settings: Settings) -> (World, [BodyId; 3]) {
    let mut w = World::new(settings);
    let ball = Shape::Sphere { radius: Meters::new(0.005) };
    let mut add = |at: DVec3| {
        let mut desc = BodyDesc::dynamic(ball, Material::STEEL, Pose::at(at));
        desc.velocity = DVec3::X * 12.0;
        w.add_body(&desc).unwrap()
    };
    let row = [0.0, 0.04, 0.08].map(|x| add(DVec3::X * x));
    for k in 0..12 {
        add(DVec3::new(0.0, 0.0, 1.0 + 0.5 * f64::from(k)));
    }
    (w, row)
}

/// The ball in the middle is braked to rest in the step after a search. It alone is looked for again, the search of every body goes on as it was due, and the ball behind, which
/// kept to its path, stops on it; knocked on, it is looked for again and stops on the first ball, braked too by then.
#[test]
fn a_body_that_strays_is_found_by_those_that_did_not() {
    let (mut w, row) = flight(Settings { gravity: DVec3::ZERO, detect_steps: 4, ..Settings::default() });
    w.step();
    assert_eq!(w.since_detect, 0);
    let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * 0.005_f64.powi(3);
    let h = w.settings().step.value();
    let mut nearest = f64::INFINITY;
    for step in 0..40 {
        if step < 2 {
            let b = row[1 + step];
            w.apply_force(b, DVec3::X * (-12.0 * mass / h), w.pose(b).unwrap().position);
        }
        w.step();
        if step == 0 {
            assert_eq!(w.since_detect, 1, "every body was searched for");
            let found = (w.at(row[0]), w.at(row[1]));
            assert!(w.contacts.pairs().iter().any(|p| (p.a, p.b) == found), "the ball behind was not found");
        }
        let x = row.map(|b| w.pose(b).unwrap().position.x);
        nearest = nearest.min(x[1] - x[0] - 0.01).min(x[2] - x[1] - 0.01);
    }
    assert!(nearest > -1e-3, "one went {} mm into another", -nearest * 1e3);
    assert_eq!(w.faults(), 0);
}

/// Sixty cubes tumble onto the ground with contacts found once in four steps: they come down alike on one thread and on four, and from a copy taken between two searches; no
/// deeper into one another over a dozen falls than with contacts found at every step; and those that stray are looked for on their own.
#[test]
fn a_tumbling_heap_is_the_same_on_any_threads_and_from_a_copy() {
    let run = |(threads, every): (usize, usize), fall: u32, copied: bool| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut w = World::new(Settings { detect_steps: every, ..Settings::default() });
            ground(&mut w);
            let shape = Shape::cuboid(DVec3::splat(0.4));
            let mut cubes = Vec::new();
            for k in 0..60_u32 {
                let (i, j, y) = (f64::from(k % 2), f64::from(k / 2 % 2), f64::from(k / 4));
                let turn =
                    kn_math::DQuat::from_scaled_axis(DVec3::new(0.7 * f64::from(k + 60 * fall), 1.3 + i, 2.1 * j));
                let at = DVec3::new(0.75 * i, 0.5 + 0.75 * y, 0.75 * j);
                cubes.push(w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, turn))).unwrap());
            }
            let (mut deepest, mut early) = (0.0, 0);
            for step in 0..480 {
                if copied && step == 131 {
                    w = w.clone();
                }
                let before = w.scheduled_searches();
                w.step();
                early += u32::from(w.since_detect > 0 && w.scheduled_searches() > before);
                deepest =
                    kn_math::det::max(deepest, w.clone().deepest_overlap().map_or(0.0, |(_, _, deep)| deep.value()));
            }
            let bits: Vec<u64> = cubes
                .iter()
                .flat_map(|&b| {
                    let p = w.pose(b).unwrap();
                    p.position.to_array().into_iter().chain(p.rotation.to_array()).map(f64::to_bits)
                })
                .collect();
            (bits, deepest, early)
        })
    };
    let (one, _, early) = run((1, 4), 0, false);
    assert!(early > 40, "only {early} searches for those that strayed");
    assert!(run((4, 4), 0, false).0 == one, "another number of threads, another fall");
    assert!(run((4, 4), 0, true).0 == one, "a copy falls otherwise than its world");
    // One fall's deepest is chance, 15 mm to 70: over sixty, 32.3 mm with the strayed looked for and 32.4 with a search at every step, each to 2.
    let deepest = |every: usize| (0..12).map(|fall| run((4, every), fall, false).1).sum::<f64>() / 12.0;
    let (strayed, each) = (deepest(4), deepest(1));
    assert!(strayed < 1.3 * each, "{strayed} m into one another, and {each} m with contacts found at every step");
}
