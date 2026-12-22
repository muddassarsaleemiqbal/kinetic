use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, Strata};
use kn_units::{CubicMeters, Meters, Seconds};

use super::{Groundwater, Sump, fine, stands};

/// A pit 3 m by 2 m and 1 m deep, cells and 40 µm units.
const PIT: [i64; 2] = [24, 16];
const DEEP: i64 = 25_000;
/// The land's table, m: half a metre over its floor.
const TABLE: Meters = Meters::new(-0.5);

/// The pit in 4 m of sand, and the water under it.
fn dug() -> (Terrain, Groundwater) {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Sand, 100_000)])));
    let cut = |(x, z)| Commit { body: 0, sub: 0, edit: Edit::Cut { cell: CellPos::new(x, z), units: DEEP } };
    let cuts = (0..PIT[1]).flat_map(|z| (0..PIT[0]).map(move |x| (x, z))).map(cut).collect();
    let _ = terrain.step(cuts, &Weather::default(), Seconds::new(1.0 / 240.0));
    let water = Groundwater::new(&terrain, (Meters::new(1.5), Meters::new(1.0)), TABLE).unwrap();
    (terrain, water)
}

/// The water standing in the pit, m³.
fn pool(terrain: &Terrain) -> f64 {
    let metres = (0..2).flat_map(|z| (0..3).map(move |x| [x, z]));
    metres.flat_map(fine).map(|c| stands(terrain.world(), c) / 64.0).sum()
}

/// Kept dry by its pump for an hour, the pit's 10 m of wall let through at least Edelman's `2 s √(T S_y t / π)` a metre, straight
/// ditches' share, with `s = 0.5 m`, `T` 6.5e-5 m/s over the 3 to 3.5 m of wet sand and `S_y` 0.346: 2.9 m³, and the water that comes round its
/// corners on top, less than as much again. The table falls round it, and the ground's account closes.
#[test]
fn a_pit_under_the_table_fills_as_long_as_nobody_pumps() {
    let (mut terrain, mut water) = dug();
    let sump = Sump { at: CellPos::new(12, 8), inlet: Meters::new(0.0), reach: Meters::new(2.0) };
    let mut pumped = 0.0;
    for _ in 0..360 {
        water.step(&mut terrain, Seconds::new(10.0));
        pumped += sump.draw(&mut terrain, CubicMeters::new(1.0)).value();
    }
    assert!((2.9..5.8).contains(&pumped), "{pumped} m³");
    assert!((water.came().value() - pumped - pool(&terrain)).abs() < 1e-6, "{:?}, {pumped}", water.came());
    let beside = water.table(CellPos::new(36, 8)).value();
    assert!((-0.95..-0.55).contains(&beside), "{beside}");
    assert!((water.table(CellPos::new(200, 8)) - TABLE).value().abs() < 0.01);
    // The pump stops, and in twelve hours the pit is full to within 5 cm of it.
    for _ in 0..240 {
        water.step(&mut terrain, Seconds::new(180.0));
    }
    let level = terrain.world().surface(CellPos::new(12, 8)) + stands(terrain.world(), CellPos::new(12, 8));
    assert!((-0.55..=-0.5).contains(&level), "{level}");
}
