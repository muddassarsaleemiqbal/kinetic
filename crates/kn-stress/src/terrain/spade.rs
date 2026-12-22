//! A person's spade on a terrain scene: digs where they point, and lays the soil it holds down again where they point,
//! so they can bank a stream up or lead it off.
//!
//! It works on the ground between two steps, as running water does ([`Terrain::wash`]), so soft soil slumps into the hole
//! and a steep side caves as it would behind a machine. What it holds is the site's own spare soil (what no machine took):
//! no tick is made or lost, and nothing can be laid that was not dug.

use kn_terrain::Terrain;
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, PatchKey};

/// How far to each side of the cell pointed at it reaches, cells: a blade 0.375 m wide.
const REACH: i64 = 1;
/// Slices it takes at a stroke, and the soil in one off one cell, ticks: 25 g, 1 mm. A stroke a beat goes down 0.3 m in a
/// second.
const SLICES: u32 = 5;
const SLICE: u32 = 40_000;

/// Digs a stroke's depth out from under the cells round `at`, into `held`.
pub(super) fn dig(terrain: &mut Terrain, at: CellPos, held: &mut Ledger) {
    for cell in blade(at) {
        terrain.make(PatchKey::of(cell));
        for _ in 0..SLICES {
            let Some((kind, there)) = terrain.washable(cell) else { break };
            let out = terrain.wash(cell, kind, there.min(SLICE));
            if !held.add(kind, u64::from(out)) {
                terrain.settle(cell, kind, out);
            }
        }
    }
}

/// Lays as much as a stroke digs out of `held`, evenly on the cells round `at`: what it has, where that is less.
pub(super) fn lay(terrain: &mut Terrain, at: CellPos, held: &mut Ledger) {
    for cell in blade(at) {
        let part = held.take(u64::from(SLICES * SLICE));
        terrain.make(PatchKey::of(cell));
        for kind in SoilKind::ALL {
            terrain.settle(cell, kind, u32::try_from(part.ticks(kind)).unwrap_or(0));
        }
    }
}

/// The cells under the blade.
pub(super) fn blade(at: CellPos) -> impl Iterator<Item = CellPos> {
    (-REACH..=REACH).flat_map(move |z| (-REACH..=REACH).map(move |x| CellPos::new(at.x + x, at.z + z)))
}
