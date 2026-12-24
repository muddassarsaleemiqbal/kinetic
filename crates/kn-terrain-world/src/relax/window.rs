//! A block's cells and the ring of cells around it, as surface heights: what one block's plan reads.

use kn_terrain_soil::SoilKind;

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos};
use crate::world::World;

/// Cells along a window's side: the block's 16 and one on each side.
const SIDE: i64 = BLOCK_CELLS + 2;

/// The loose soil's height on a cell, in 40 µm units: each kind's ticks over its loose density, since one unit of
/// soil at `ρ` kg/m³ weighs exactly `ρ` ticks (`terrain.md` §2.4).
pub(crate) fn loose_units(ticks: [u32; 8]) -> f64 {
    SoilKind::ALL
        .iter()
        .zip(ticks)
        .filter(|&(_, n)| n > 0)
        .map(|(k, n)| f64::from(n) / k.params().loose_density.value())
        .sum()
}

/// Surface heights on a block and its ring.
pub(crate) struct Window {
    heights: Vec<f64>,
}

impl Window {
    /// The window around block `key`.
    pub(crate) fn around(world: &World, key: BlockKey) -> Self {
        let o = key.origin();
        let read = world.heights(CellPos::new(o.x - 1, o.z - 1), [SIDE; 2]);
        // A solid height is at most ±2⁵³ units: exact as a float.
        let heights =
            read.into_iter().map(|(solid, loose)| i32::try_from(solid).map_or(0.0, f64::from) + loose).collect();
        Self { heights }
    }

    /// The surface at local `lx`, `lz` (each `-1..=16`).
    pub(crate) fn height(&self, lx: i64, lz: i64) -> f64 {
        let i = usize::try_from((lz + 1) * SIDE + (lx + 1)).unwrap_or(usize::MAX);
        self.heights.get(i).copied().unwrap_or(0.0)
    }
}
