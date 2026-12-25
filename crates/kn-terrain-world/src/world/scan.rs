//! The ground read over many cells at once: each patch, each block and each four nodes of the macro ground looked up once for the 16 by 16 cells they
//! cover, and not once a cell (`docs/decisions.md` §1271).

use kn_units::Meters;

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PatchKey, UNIT};
use crate::loose::{Heights, LooseBlock};
use crate::macro_tile::Nodes;
use crate::patch::FinePatch;
use crate::world::{Spot, World};

/// A block's cells across.
const BLOCK_ROW: usize = 16;
const _: () = assert!(BLOCK_CELLS == 16);

/// What the 16 by 16 cells of a loose block lie on and under.
struct Square<'a> {
    patch: Option<&'a FinePatch>,
    loose: Option<Heights<'a>>,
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
        if let (Some(loose), Some(read)) = (&self.loose, out.get_mut(start..)) {
            let mut heights = [0.0; BLOCK_ROW];
            loose.add_units(from.in_block(), heights.get_mut(..cells).unwrap_or(&mut []));
            read.iter_mut().zip(heights).for_each(|((_, high), units)| *high = units);
        }
    }

    /// Puts the surface's height, solid ground and loose soil together, at the cells from `from` east, all in the square, into `out`: no number where
    /// the solid is past any height.
    fn tops(&self, from: CellPos, out: &mut [f64]) {
        let at = from.in_patch();
        if let Some(banks) = self.patch.and_then(|p| p.bank.get(at..at + out.len())) {
            out.iter_mut().zip(banks).for_each(|(high, &b)| *high = f64::from(b));
        } else {
            let units = self.nodes.heights_from(from).map(|units| i32::try_from(units).map_or(f64::NAN, f64::from));
            out.iter_mut().zip(units).for_each(|(high, units)| *high = units);
        }
        if let Some(loose) = &self.loose {
            loose.add_units(from.in_block(), out);
        }
    }
}

/// The ground at one cell after another, its patch or the nodes round it looked up again only where the next cell has others.
pub struct Walk<'a> {
    world: &'a World,
    /// The column and the row of blocks the last cell lay in, with what it lies on and under.
    at: Option<[i64; 2]>,
    patch: Option<&'a FinePatch>,
    loose: Option<&'a LooseBlock>,
    nodes: Option<Nodes>,
}

impl<'a> Walk<'a> {
    /// [`World::spot`] of `cell`.
    pub fn spot(&mut self, cell: CellPos) -> Spot<'a> {
        self.come(cell);
        let macro_units = self.nodes.map_or(0, |nodes| nodes.height_units(cell));
        Spot::on(self.world, cell, self.patch, macro_units)
    }

    /// [`World::solid_units`] of `cell`.
    pub fn solid_units(&mut self, cell: CellPos) -> i64 {
        self.come(cell);
        let bank = self.patch.and_then(|p| p.bank(cell)).map(i64::from);
        bank.or_else(|| self.nodes.map(|n| n.height_units(cell))).unwrap_or_else(|| self.world.solid_units(cell))
    }

    /// [`World::surface`] of `cell`.
    pub fn surface(&mut self, cell: CellPos) -> f64 {
        let solid = i32::try_from(self.solid_units(cell)).map_or(0.0, f64::from);
        (solid + self.loose_high(cell)) * UNIT.value()
    }

    /// How high the loose soil on `cell` lies ([`World::loose_high`]).
    pub(crate) fn loose_high(&mut self, cell: CellPos) -> f64 {
        self.come(cell);
        self.loose.map_or(0.0, |b| b.units(cell.in_block()))
    }

    /// [`World::loose_ticks`] of `cell`.
    pub fn loose_ticks(&mut self, cell: CellPos) -> [u32; 8] {
        self.come(cell);
        self.loose.map_or([0; 8], |b| b.cell(cell.in_block()))
    }

    /// Looks up what `cell` lies on, where it is another's block than the last one's.
    #[inline]
    fn come(&mut self, cell: CellPos) {
        let block = [cell.x, cell.z].map(|at| at.div_euclid(BLOCK_CELLS));
        if self.at != Some(block) {
            self.at = Some(block);
            self.look(cell);
        }
    }

    /// Looks up what `cell` lies on.
    fn look(&mut self, cell: CellPos) {
        self.loose = self.world.loose.get(BlockKey::of(cell));
        self.patch = self.world.patches.get(PatchKey::of(cell));
        self.nodes = self.patch.is_none().then(|| self.world.ground.nodes(cell));
    }
}

impl World {
    /// The ground, to be read along some way.
    #[must_use]
    pub const fn walk(&self) -> Walk<'_> {
        Walk { world: self, at: None, patch: None, loose: None, nodes: None }
    }

    /// Whether neither loose soil nor fill can lie within `reach` of the point `x` east, `z` south, the squares of ground round there having none.
    #[must_use]
    pub fn is_bare(&self, [x, z]: [Meters; 2], reach: Meters) -> bool {
        let r = reach.value().abs();
        let corner = |by: f64| {
            let cell = CellPos::under(Meters::new(x.value() + by), Meters::new(z.value() + by));
            [cell.x, cell.z].map(|at| at.div_euclid(BLOCK_CELLS))
        };
        let ([west, north], [east, south]) = (corner(-r), corner(r));
        (north..=south).all(|z| {
            (west..=east).all(|x| {
                let first = CellPos::new(x * BLOCK_CELLS, z * BLOCK_CELLS);
                self.loose.get(BlockKey::of(first)).is_none()
                    && self.patches.get(PatchKey::of(first)).is_none_or(|p| p.fill.is_empty())
            })
        })
    }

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
                let (west, east) = ((x * BLOCK_CELLS).max(from.x), ((x + 1) * BLOCK_CELLS).min(from.x + across));
                square.read(CellPos::new(west, z), usize::try_from(east - west).unwrap_or(0), &mut out);
            }
        }
        out
    }

    /// The surface's height at the same cells, as [`Self::surface`] has it, in 40 µm units: no number where the solid is past any height.
    pub(crate) fn tops(&self, from: CellPos, [across, down]: [i64; 2]) -> Vec<f64> {
        let count = |n: i64| usize::try_from(n).unwrap_or(0);
        let wide = count(across);
        let mut out = vec![0.0; wide * count(down)];
        // Square by square, each square's rows a whole row of `out` apart.
        let squares = |from: i64, n: i64| {
            let block = |at: i64| at.div_euclid(BLOCK_CELLS);
            (block(from)..=block(from + n - 1))
                .map(move |b| ((b * BLOCK_CELLS).max(from), ((b + 1) * BLOCK_CELLS).min(from + n)))
        };
        for ((north, south), (west, east)) in
            squares(from.z, down).flat_map(|z| squares(from.x, across).map(move |x| (z, x)))
        {
            let square = self.square(CellPos::new(west, north));
            let first = count(north - from.z) * wide + count(west - from.x);
            let rows = out.get_mut(first..).unwrap_or(&mut []).chunks_mut(wide.max(1));
            for (z, row) in (north..south).zip(rows) {
                if let Some(row) = row.get_mut(..count(east - west)) {
                    square.tops(CellPos::new(west, z), row);
                }
            }
        }
        out
    }

    /// No cell of patch `key` has its solid ground lower than this, 40 µm units.
    pub(crate) fn lowest_in(&self, key: PatchKey) -> i64 {
        if let Some(patch) = self.patches.get(key) {
            return i64::from(patch.bank.iter().copied().fold(i32::MAX, i32::min));
        }
        let o = key.origin();
        let corners =
            [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(x, z)| CellPos::new(o.x + x * BLOCK_CELLS, o.z + z * BLOCK_CELLS));
        corners.map(|corner| self.ground.nodes(corner).lowest()).into_iter().min().unwrap_or(i64::MIN)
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
            loose: self.loose.get(BlockKey::of(cell)).map(Heights::of),
            nodes: self.ground.nodes(cell),
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_terrain_soil::SoilKind;

    use super::*;
    use crate::macro_tile::{MACRO_CELLS_PER_TILE, MacroCell, MacroMap, MacroTile};
    use crate::strata::Strata;

    /// Over a hill that is part made and part not, with up to five kinds of soil on it, the tops are the solid ground's heights and the soil's as each cell
    /// has them, and a walk's spots are the world's.
    #[test]
    fn tops_are_each_cells_own() {
        let mut map = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)]));
        let mut tile = MacroTile::filled(MacroCell::default());
        let side = MACRO_CELLS_PER_TILE;
        for (i, j) in (0..side).flat_map(|i| (0..side).map(move |j| (i, j))) {
            tile.cell_mut(i, j).unwrap().elevation_mm = i32::try_from(137 * i - 53 * j + (i * j) % 7).unwrap();
        }
        map.set_tile(0, 0, tile);
        let mut w = World::new(map);
        for n in 0..60i64 {
            let cell = CellPos::new(100 + (n * 37) % 50, 100 + (n * 23) % 50);
            w.set_bank(cell, i32::try_from(w.solid_units(cell) - 40 * (n % 9)).unwrap());
            for kind in SoilKind::ALL
                .into_iter()
                .cycle()
                .skip(usize::try_from(n % 8).unwrap())
                .take(usize::try_from(n % 6).unwrap())
            {
                assert!(w.deposit(cell, kind, 1_000 + u32::try_from(n).unwrap() * 77));
            }
        }
        for (from, size) in
            [(CellPos::new(83, 91), [48, 48]), (CellPos::new(127, 127), [18, 18]), (CellPos::new(143, 90), [1, 5])]
        {
            let tops = w.tops(from, size);
            let (mut walk, mut cells) = (w.walk(), 0);
            for ((top, (solid, loose)), n) in tops.iter().zip(w.heights(from, size)).zip(0i64..) {
                let cell = CellPos::new(from.x + n % size[0], from.z + n / size[0]);
                assert_eq!(*top, f64::from(i32::try_from(solid).unwrap()) + loose, "{cell:?}");
                assert_eq!((solid, loose), (w.solid_units(cell), w.loose_high(cell)), "{cell:?}");
                let (spot, own) = (walk.spot(cell), w.spot(cell));
                assert_eq!((spot.heights(), spot.surface()), (own.heights(), own.surface()), "{cell:?}");
                cells += 1;
            }
            assert_eq!(cells, size[0] * size[1]);
        }
    }
}
