use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, MacroMap, Strata};
use kn_units::{Meters, MetersPerSecond, Pascals};

use super::*;
use crate::Weather;

/// Units in a metre.
const PER_METER: i64 = 25_000;

/// A whole number under `below`, the next of a run of them (Marsaglia's xorshift, *J. Stat. Softw.* 8, 2003).
fn next(seed: &mut u64, below: i64) -> i64 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    i64::try_from(*seed >> 33).unwrap() % below
}

/// Thirty bodies, ten to a line, 20 m from one to the next and every third one within 2 m of the last: each presses, cuts, digs, shoves, drops
/// and throws soil about its own place, on the sides of a pit 2 m deep it began by digging.
fn edits(step: u64, seed: &mut u64) -> Vec<Commit> {
    let mut out = Vec::new();
    for body in 0..30u32 {
        let (n, line) = (i64::from(body % 10), i64::from(body / 10));
        let middle = CellPos::new(160 * n - if n % 3 == 2 { 146 } else { 0 }, 160 * line);
        if step == 0 {
            let units = i32::try_from(-2 * PER_METER).unwrap();
            for (sub, (dx, dz)) in (0..).zip((0..6).flat_map(|z| (0..6).map(move |x| (x, z)))) {
                let cell = CellPos::new(middle.x + dx, middle.z + dz);
                out.push(Commit { body, sub, edit: Edit::Bank { cell, units } });
            }
        }
        for sub in 100..112 {
            let mut near = |wide: i64| {
                let [dx, dz] = [(); 2].map(|()| next(seed, 2 * wide) - wide);
                CellPos::new(middle.x + dx, middle.z + dz)
            };
            let (cell, to) = (near(12), near(12));
            let beside = |by: i64| CellPos::new(cell.x + by, cell.z);
            let (floor, ticks) = (-next(seed, PER_METER), u32::try_from(next(seed, 40_000_000)).unwrap());
            let pressure = Pascals::new(f64::from(ticks % 300_000));
            let edit = match next(seed, 8) {
                0..3 => Edit::Press { cell, floor, pressure, berms: [beside(-2), beside(2)], right: 30_000 },
                3 => Edit::Cut { cell, units: next(seed, PER_METER / 4) },
                4 => Edit::Dig { cell, floor, pressure, to: beside(3) },
                5 => Edit::Shift { cell, leave: Meters::new(0.05), to },
                6 => Edit::Deposit { cell, kind: SoilKind::Loam, ticks },
                _ => Edit::Launch {
                    kind: SoilKind::Sand,
                    ticks: ticks / 100,
                    position: [cell.x, 16, cell.z].map(|n| CELL * f64::from(i32::try_from(n).unwrap())),
                    velocity: [MetersPerSecond::new(1.0); 3],
                },
            };
            out.push(Commit { body, sub, edit });
        }
    }
    out
}

/// Bodies whose edits could meet are one party and the others are not, and the ground, the soil each body cut and what flies are the same to the last
/// tick on one thread, one edit after another, and on four, a party at a time.
#[test]
fn bodies_apart_change_the_ground_side_by_side_as_in_turn() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut terrain = Terrain::new(MacroMap::flat(
                0,
                Strata::new(&[(SoilKind::Loam, PER_METER), (SoilKind::Clay, 4 * PER_METER)]),
            ));
            let mut seed = 0x9E37_79B9_7F4A_7C15;
            let mut most = 0;
            for step in 0..40 {
                let commits = edits(step, &mut seed);
                let reach = |list: &Vec<Commit>| list.iter().filter_map(|c| c.edit.names()).reduce(round);
                let mut heads = parties(&by_body(commits.clone()).iter().map(reach).collect::<Vec<_>>());
                heads.sort_unstable();
                heads.dedup();
                most = most.max(heads.len());
                let _ = terrain.step(commits, &Weather::default(), Seconds::new(1.0 / 240.0));
            }
            (terrain, most)
        })
    };
    let ((alone, parties), (together, _)) = (run(1), run(4));
    assert_eq!(parties, 21, "thirty bodies, nine of them close by another");
    assert!(alone.world().block_count() > 100 && !alone.cut().is_empty());
    assert!(alone == together);
}
