//! Scene B (fleet): twenty of scene A's machines working at once, 30 m apart; and scene F: one machine, the twenty,
//! the harness (C), the grid (D) and the hydraulics (E) stepped as whole-frame islands at 240 Hz.

use kn_math::DVec3;

use crate::Stage;
use crate::archipelago::{Island, IslandScene, Movable};
use crate::scenes::grid::Grid;
use crate::scenes::harness::Harness;
use crate::scenes::hydraulics;
use crate::scenes::machine::{Worked, coupled_world};

/// Machines in the fleet at scale 1, and their spacing, m.
const MACHINES: u32 = 20;
const SPACING: f64 = 30.0;

/// Builds `n` machines of scale 1 in rows of five, each on its own stage as an island.
fn machine_islands(n: u32, z0: f64, first: u32, seed: u64) -> Vec<Island> {
    (0..n)
        .filter_map(|m| {
            let mut stage = Stage::new(coupled_world());
            let origin = DVec3::new(f64::from(m % 5) * SPACING, 0.0, z0 + f64::from(m / 5) * SPACING);
            let w = Worked::add(&mut stage, origin, 1, first + m, seed.wrapping_add(u64::from(m)))?;
            let part: Box<dyn Movable> = Box::new(w);
            Some(Island::new(stage, vec![part]))
        })
        .collect()
}

/// Scene B (fleet) at scale `k`: `20 k` machines stepped as whole-frame islands.
#[must_use]
pub fn fleet(k: u32, seed: u64) -> IslandScene {
    IslandScene::new(machine_islands(MACHINES * k.max(1), 0.0, 1, seed), 4)
}

/// Scene F at scale `k`: every other scene's parts at scale `k` as whole-frame islands (`1 + 20 k` machines, plus
/// the harness, grid and hydraulics).
#[must_use]
pub fn everything(k: u32, seed: u64) -> IslandScene {
    let k = k.max(1);
    let mut islands = machine_islands(1 + MACHINES * k, 0.0, 1, seed);
    let mut h_stage = Stage::new(coupled_world());
    let h_part: Box<dyn Movable> = Box::new(Harness::add(&mut h_stage, k, seed));
    islands.push(Island::new(h_stage, vec![h_part]));
    let mut g_stage = Stage::new(coupled_world());
    let g_part: Box<dyn Movable> = Box::new(Grid::add(&mut g_stage, k, seed));
    islands.push(Island::new(g_stage, vec![g_part]));
    // West of the machines, clear of them.
    let mut r_stage = Stage::new(coupled_world());
    if let Some(r) = hydraulics::build(&mut r_stage, DVec3::new(-60.0, 0.0, 0.0), k, seed) {
        let r_part: Box<dyn Movable> = Box::new(r);
        islands.push(Island::new(r_stage, vec![r_part]));
    }
    IslandScene::new(islands, 4)
}
