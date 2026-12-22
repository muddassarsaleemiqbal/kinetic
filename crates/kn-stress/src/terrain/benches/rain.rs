//! Bench 7: rain and running water (`air-water-hydro.md` §2.4). Three spoil heaps of one shape, sand, loam and clay, each
//! beside the pit its soil came from, in a cloudburst of 100 mm an hour, a ditch bringing 2 L/s to the top of each. The
//! water runs down the heaps, cuts gullies by WEPP's rill law and carries the soil into the pits, which fill to a
//! level; the soils differ in how readily they wash (`kn_couple_terrain::erodible`).
//!
//! The ground has water in it (`terrain.md` §10.2 Q3): in moist ground its table stands 30 cm over the pits' floors, in
//! saturated ground 70, in dry ground deep under them. The sand's pit fills in minutes and its walls run in with it; the
//! loam's takes hours and the clay's weeks. A pump stands by each.

use kn_physics::{Settings, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, Strata};
use kn_units::{Meters, MetersPerSecond, Seconds};

use super::super::{Pump, Site};
use super::ground::{Band, banded};
use super::pick::Wetness;

/// The soils, each on a band of its own across z, and the bands' width, cells: 8 m.
const SOILS: [SoilKind; 3] = [SoilKind::Sand, SoilKind::Loam, SoilKind::Clay];
const APART: i64 = 64;
/// Where the bands start, cells.
const FROM: i64 = 24;
/// A pit's low corner along x, its size, cells (3 m by 2 m), and its depth, 40 µm units (1 m); and how far west of it
/// its heap's middle is and the heap's half width, cells.
const PIT: i64 = 176;
const SIZE: (i64, i64) = (24, 16);
const DEEP: i64 = 25_000;
const BACK: i64 = 16;
const HALF: i64 = 8;
/// The cloudburst, m/s, and what each ditch brings a step on its cell of 1/64 m², nm: 2 L/s.
const RAIN: f64 = 0.1 / 3600.0;
const DITCH: u32 = 533_333;
/// The table's height by the ground's wetness, dry, moist and saturated, m; and how high the pumps' hoses end.
const TABLES: [f64; 3] = [-3.0, -0.7, -0.3];
const HOSE: Meters = Meters::new(0.5);
/// Steps the heaps slump for before the bench starts: 4 s.
const SLUMPS: u32 = 960;

/// The middle row of soil `n`'s heap and pit, cells.
const fn row(n: i64) -> i64 {
    FROM + APART * n
}

/// Bench 7, its ground as wet as `wet`.
pub(super) fn bench(wet: Wetness) -> Site {
    let deep = |kind| Strata::new(&[(kind, 100_000)]);
    let edge = |n: i64| Meters::new(super::ground::f64_of(row(n) - APART / 2) / 8.0).value();
    let bands =
        (0..).zip(SOILS).map(|(n, kind)| Band { z: [edge(n), edge(n + 1)], strata: deep(kind), moisture: wet.byte() });
    let mut terrain = Terrain::new(banded(deep(SoilKind::Loam), wet.byte(), bands.collect()));
    let tops: Vec<CellPos> = (0..).zip(SOILS).map(|(n, _)| CellPos::new(PIT - BACK, row(n))).collect();
    dig(&mut terrain, &tops);
    let rain = Weather { rain: MetersPerSecond::new(RAIN), ..Weather::default() };
    let table = match wet {
        Wetness::Dry => TABLES[0],
        Wetness::Moist => TABLES[1],
        Wetness::Saturated => TABLES[2],
    };
    let pumps = tops.iter().map(|top| Pump::new(CellPos::new(PIT + SIZE.0 / 2, top.z), HOSE)).collect();
    let mid = tops.get(1).copied().unwrap_or(CellPos::new(PIT, FROM));
    let at = |n: i64| Meters::new(super::ground::f64_of(n) / 8.0);
    let site = Site::new(World::new(Settings::default()), terrain, rain, Vec::new());
    let middle = (at(mid.x + BACK / 2), at(mid.z));
    let site = site.draining(middle.0, middle.1).watered(middle, Meters::new(table), pumps);
    tops.into_iter().fold(site, |site, top| site.pouring(top, DITCH))
}

/// Digs each heap's pit, piles its soil on the heap's square, highest along the middle, and lets it slump.
fn dig(terrain: &mut Terrain, tops: &[CellPos]) {
    let (dt, calm) = (Seconds::new(1.0 / 240.0), Weather::default());
    let square = |x0: i64, z0: i64, (w, d): (i64, i64)| {
        (0..d).flat_map(move |z| (0..w).map(move |x| CellPos::new(x0 + x, z0 + z)))
    };
    let mut cuts = Vec::new();
    for (body, top) in (0u32..).zip(tops) {
        cuts.extend((0u32..).zip(square(PIT, top.z - SIZE.1 / 2, SIZE)).map(|(sub, cell)| Commit {
            body,
            sub,
            edit: Edit::Cut { cell, units: DEEP },
        }));
    }
    let _ = terrain.step(cuts, &calm, dt);
    let mut heaps = Vec::new();
    for (body, mut soil) in terrain.take_cut() {
        let Some(top) = usize::try_from(body).ok().and_then(|n| tops.get(n)) else { continue };
        let cells: Vec<CellPos> = square(top.x - HALF, top.z - HALF, (2 * HALF, 2 * HALF)).collect();
        for (sub, (cell, part)) in (0u32..).zip(shared(&mut soil, &cells)) {
            for (kind, ticks) in part {
                heaps.push(Commit { body, sub, edit: Edit::Deposit { cell, kind, ticks } });
            }
        }
    }
    let _ = terrain.step(heaps, &calm, dt);
    for _ in 0..SLUMPS {
        let _ = terrain.step(Vec::new(), &calm, dt);
    }
}

/// `soil` shared evenly over `cells`, to the last tick.
fn shared(soil: &mut Ledger, cells: &[CellPos]) -> Vec<(CellPos, Vec<(SoilKind, u32)>)> {
    let mut left = u64::try_from(cells.len()).unwrap_or(1);
    let mut out = Vec::with_capacity(cells.len());
    for &cell in cells {
        let part = soil.take(soil.total() / left.max(1));
        left = left.saturating_sub(1);
        let ticks = |kind| u32::try_from(part.ticks(kind)).unwrap_or(u32::MAX);
        out.push((cell, SoilKind::ALL.into_iter().map(|k| (k, ticks(k))).filter(|(_, n)| *n > 0).collect()));
    }
    out
}

#[cfg(test)]
mod tests;
