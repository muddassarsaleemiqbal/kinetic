//! The ground read over many cells at once: each patch, each block and each four nodes of the macro ground looked up once for the 16 by 16 cells they
//! cover, and not once a cell (`docs/decisions.md` §1271).

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PatchKey};
use crate::loose::LooseBlock;
use crate::macro_tile::Nodes;
use crate::patch::FinePatch;
use crate::world::World;

/// What the 16 by 16 cells of a loose block lie on and under.
struct Square<'a> {
    patch: Option<&'a FinePatch>,
    loose: Option<&'a LooseBlock>,
    nodes: Nodes,
}

impl Square<'_> {
    /// The solid heights and the loose soil's of the `cells` cells from `from` east, all in the square, in 40 µm units, as [`World::solid_units`] and
    /// [`World::surface`] have them, put at the end of `out`.
    fn read(&self, from: CellPos, cells: usize, out: &mut Vec<(i64, f64)>) {
        let start = out.len();
        let at = from.in_patch();
        if let Some(banks) = self.patch.and_then(|p| p.bank.get(at..at + cells)) {
            out.extend(banks.iter().map(|&b| (i64::from(b), 0.0)));
        } else {
            let east = (from.x..).take(cells);
            out.extend(east.map(|x| (self.nodes.height_units(CellPos::new(x, from.z)), 0.0)));
        }
        if let (Some(loose), Some(read)) = (self.loose, out.get_mut(start..)) {
            for ((_, high), i) in read.iter_mut().zip(from.in_block()..) {
                *high = loose.units(i);
            }
        }
    }

    /// The surface's height, solid ground and loose soil together, at the same cells, put at the end of `out`: no number where the solid is past any
    /// height.
    fn tops(&self, from: CellPos, cells: usize, out: &mut Vec<f64>) {
        let start = out.len();
        let at = from.in_patch();
        if let Some(banks) = self.patch.and_then(|p| p.bank.get(at..at + cells)) {
            out.extend(banks.iter().map(|&b| f64::from(b)));
        } else {
            let units = |x| i32::try_from(self.nodes.height_units(CellPos::new(x, from.z)));
            out.extend((from.x..).take(cells).map(|x| units(x).map_or(f64::NAN, f64::from)));
        }
        if let (Some(loose), Some(read)) = (self.loose, out.get_mut(start..)) {
            for (high, i) in read.iter_mut().zip(from.in_block()..) {
                *high += loose.units(i);
            }
        }
    }
}

/// The solid ground's height at one cell after another, its patch or the nodes round it looked up again only where the next cell has others.
pub(crate) struct Walk<'a> {
    world: &'a World,
    /// The block the last cell lay in, with what it lies on.
    at: Option<BlockKey>,
    patch: Option<&'a FinePatch>,
    nodes: Option<Nodes>,
}

impl Walk<'_> {
    /// [`World::solid_units`] of `cell`.
    pub(crate) fn solid_units(&mut self, cell: CellPos) -> i64 {
        let key = BlockKey::of(cell);
        if self.at != Some(key) {
            self.at = Some(key);
            self.patch = self.world.patches.get(PatchKey::of(cell));
            self.nodes = self.patch.is_none().then(|| self.world.ground.nodes(cell));
        }
        let bank = self.patch.and_then(|p| p.bank(cell)).map(i64::from);
        bank.or_else(|| self.nodes.map(|n| n.height_units(cell))).unwrap_or_else(|| self.world.solid_units(cell))
    }
}

impl World {
    /// The ground, to be read along some way.
    pub(crate) const fn walk(&self) -> Walk<'_> {
        Walk { world: self, at: None, patch: None, nodes: None }
    }

    /// The solid ground's height and how high loose soil lies on it, both in 40 µm units, at each of `across` cells east by `down` south from `from`,
    /// row by row.
    #[must_use]
    pub fn heights(&self, from: CellPos, size: [i64; 2]) -> Vec<(i64, f64)> {
        self.scan(from, size, |square, from, cells, out| square.read(from, cells, out))
    }

    /// The surface's height at the same cells, as [`Self::surface`] has it, in 40 µm units: no number where the solid is past any height.
    pub(crate) fn tops(&self, from: CellPos, size: [i64; 2]) -> Vec<f64> {
        self.scan(from, size, |square, from, cells, out| square.tops(from, cells, out))
    }

    /// What `read` finds in the cells of each square's row there, row by row.
    fn scan<T>(
        &self,
        from: CellPos,
        [across, down]: [i64; 2],
        read: impl Fn(&Square, CellPos, usize, &mut Vec<T>),
    ) -> Vec<T> {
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
                let (west, east) = ((x * BLOCK_CELLS).max(from.x), ((x + 1) * BLOCK_CELLS).min(from.x + across));
                read(square, CellPos::new(west, z), usize::try_from(east - west).unwrap_or(0), &mut out);
            }
        }
        out
    }

    /// The macro ground's height at the cells west, east, north and south of `cell` ([`World::original_units`]): off one look for its patch where they are
    /// all in it.
    #[must_use]
    pub fn originals_round(&self, cell: CellPos) -> [i64; 4] {
        self.spot(cell).originals_round()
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
