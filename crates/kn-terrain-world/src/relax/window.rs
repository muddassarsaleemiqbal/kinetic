//! A block's cells and the ring of cells around it, as surface heights: what one block's plan reads.

use kn_terrain_soil::SoilKind;

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos};
use crate::loose::LooseBlock;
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
        let blocks: Vec<Option<&LooseBlock>> = (-1..=1)
            .flat_map(|dz| (-1..=1).map(move |dx| (dx, dz)))
            .map(|(dx, dz)| world.loose.get(key.offset(dx, dz)))
            .collect();
        let o = key.origin();
        let mut heights = Vec::with_capacity(324);
        for lz in -1..=BLOCK_CELLS {
            for lx in -1..=BLOCK_CELLS {
                let cell = CellPos::new(o.x + lx, o.z + lz);
                // Which of the nine blocks holds it: -1, 0 or 1 block away on each axis.
                let (bx, bz) = (lx.div_euclid(BLOCK_CELLS), lz.div_euclid(BLOCK_CELLS));
                let at = usize::try_from((bz + 1) * 3 + (bx + 1)).unwrap_or(4);
                let ticks = blocks.get(at).copied().flatten().map_or([0; 8], |b| b.cell(cell.in_block()));
                // A solid height is at most ±2⁵³ units: exact as a float.
                let solid = i32::try_from(world.solid_units(cell)).map_or(0.0, f64::from);
                heights.push(solid + loose_units(ticks));
            }
        }
        Self { heights }
    }

    /// The surface at local `lx`, `lz` (each `-1..=16`).
    pub(crate) fn height(&self, lx: i64, lz: i64) -> f64 {
        let i = usize::try_from((lz + 1) * SIDE + (lx + 1)).unwrap_or(usize::MAX);
        self.heights.get(i).copied().unwrap_or(0.0)
    }
}
