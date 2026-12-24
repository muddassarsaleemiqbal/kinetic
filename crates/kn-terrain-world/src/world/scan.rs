//! The ground read over many cells at once: each patch, each block and each four nodes of the macro ground looked up once for the 16 by 16 cells they
//! cover, and not once a cell (`docs/decisions.md` §1271).

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PatchKey};
use crate::loose::LooseBlock;
use crate::macro_tile::Nodes;
use crate::patch::FinePatch;
use crate::relax::loose_units;
use crate::world::World;

/// What the 16 by 16 cells of a loose block lie on and under.
struct Square<'a> {
    patch: Option<&'a FinePatch>,
    loose: Option<&'a LooseBlock>,
    nodes: Nodes,
}

impl Square<'_> {
    /// `cell`'s solid height and its loose soil's, in 40 µm units, as [`World::solid_units`] and [`World::surface`] have them.
    fn at(&self, cell: CellPos) -> (i64, f64) {
        let solid = self.patch.and_then(|p| p.bank(cell)).map_or_else(|| self.nodes.height_units(cell), i64::from);
        (solid, self.loose.map_or(0.0, |b| loose_units(b.cell(cell.in_block()))))
    }
}

impl World {
    /// The solid ground's height and how high loose soil lies on it, both in 40 µm units, at each of `across` cells east by `down` south from `from`,
    /// row by row.
    #[must_use]
    pub fn heights(&self, from: CellPos, [across, down]: [i64; 2]) -> Vec<(i64, f64)> {
        let mut out = Vec::with_capacity(usize::try_from(across.max(0) * down.max(0)).unwrap_or(0));
        let blocks = |at: i64| at.div_euclid(BLOCK_CELLS);
        let (first, last) = (blocks(from.x), blocks(from.x + across - 1));
        let mut row: Vec<Square> = Vec::new();
        let mut squares = i64::MIN;
        for z in from.z..from.z + down {
            if blocks(z) != squares {
                squares = blocks(z);
                row = (first..=last).map(|x| self.square(CellPos::new(x * BLOCK_CELLS, z))).collect();
            }
            for (x, square) in (first..).zip(&row) {
                let cells = (x * BLOCK_CELLS).max(from.x)..((x + 1) * BLOCK_CELLS).min(from.x + across);
                out.extend(cells.map(|x| square.at(CellPos::new(x, z))));
            }
        }
        out
    }

    /// The block's square that `cell` lies in.
    fn square(&self, cell: CellPos) -> Square<'_> {
        Square {
            patch: self.patches.get(PatchKey::of(cell)),
            loose: self.loose.get(BlockKey::of(cell)),
            nodes: self.ground.nodes(cell),
        }
    }
}
