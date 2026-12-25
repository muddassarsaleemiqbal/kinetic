//! The macro map: every tile, and one cell value for the ground no tile covers.

use crate::coord::{CellPos, TileKey};
use crate::directory::Directory;
use crate::macro_tile::{MACRO_CELLS_PER_TILE, MacroCell, MacroTile};
use crate::strata::Strata;

/// Height units (40 µm) in a millimetre.
const UNITS_PER_MM: i64 = 25;

/// The macro ground.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MacroMap {
    base: MacroCell,
    tiles: Directory<TileKey, MacroTile>,
    /// The strata profiles the cells name, by index.
    palette: Vec<Strata>,
}

impl MacroMap {
    /// Flat ground at `elevation_mm` everywhere over `strata` (profile 0), until tiles are set.
    #[must_use]
    pub fn flat(elevation_mm: i32, strata: Strata) -> Self {
        Self {
            base: MacroCell { elevation_mm, ..MacroCell::default() },
            tiles: Directory::new(),
            palette: vec![strata],
        }
    }

    /// The same map, the ground no tile covers at moisture `byte` before weather (`0..=255` for saturation `0..=1`).
    #[must_use]
    pub fn with_moisture(self, byte: u8) -> Self {
        Self { base: MacroCell { base_moisture: byte, ..self.base }, ..self }
    }

    /// Adds a strata profile and returns its index for [`MacroCell::strata`].
    pub fn add_strata(&mut self, strata: Strata) -> u16 {
        self.palette.push(strata);
        u16::try_from(self.palette.len().saturating_sub(1)).unwrap_or(u16::MAX)
    }

    /// The strata profile `index`; profile 0 where there is no such profile.
    #[must_use]
    pub fn strata(&self, index: u16) -> Option<&Strata> {
        self.palette.get(usize::from(index)).or_else(|| self.palette.first())
    }

    /// The strata profile under a fine cell: its macro cell's (the node north-west of its centre).
    #[must_use]
    pub fn strata_index(&self, cell: CellPos) -> u16 {
        self.node((2 * cell.x + 1).div_euclid(32), (2 * cell.z + 1).div_euclid(32)).strata
    }

    /// The moisture before weather under a fine cell (`0..=255` for saturation `0..=1`): its macro cell's, by the
    /// same node as its strata.
    #[must_use]
    pub fn base_moisture(&self, cell: CellPos) -> u8 {
        self.node((2 * cell.x + 1).div_euclid(32), (2 * cell.z + 1).div_euclid(32)).base_moisture
    }

    /// Sets the tile at tile coordinates `tx`, `tz`.
    pub fn set_tile(&mut self, tx: i64, tz: i64, tile: MacroTile) {
        let key = TileKey::at(tx, tz);
        let _ = self.tiles.remove(key);
        let _ = self.tiles.get_or_insert_with(key, || tile);
    }

    /// The macro cell whose north-west node is at macro node `i`, `j` (2 m apart).
    #[must_use]
    pub fn node(&self, i: i64, j: i64) -> MacroCell {
        let side = MACRO_CELLS_PER_TILE;
        let key = TileKey::at(i.div_euclid(side), j.div_euclid(side));
        self.tiles.get(key).and_then(|t| t.cell(i.rem_euclid(side), j.rem_euclid(side))).copied().unwrap_or(self.base)
    }

    /// The lowest and the highest the ground stands over the cells from `from` to `to`, in 40 µm units: the range of
    /// the macro nodes round them, which the bilinear interpolation between them never leaves.
    #[must_use]
    pub fn range_units(&self, from: CellPos, to: CellPos) -> [i64; 2] {
        let node = |c: i64| (2 * c + 1).div_euclid(32);
        let (mut low, mut high) = (i64::MAX, i64::MIN);
        for j in node(from.z)..=node(to.z) + 1 {
            for i in node(from.x)..=node(to.x) + 1 {
                let units = i64::from(self.node(i, j).elevation_mm) * UNITS_PER_MM;
                low = low.min(units);
                high = high.max(units);
            }
        }
        [low, high]
    }

    /// The ground's height at a fine cell's centre, in 40 µm units: the four surrounding nodes interpolated
    /// bilinearly in exact integers and rounded down, so every machine gives the same number.
    #[must_use]
    pub fn height_units(&self, cell: CellPos) -> i64 {
        self.nodes(cell).height_units(cell)
    }

    /// [`Self::height_units`] of the cells `at`, which lie next to `cell`: the nodes looked up once where they are round them all.
    pub(crate) fn heights_at<const N: usize>(&self, cell: CellPos, at: [CellPos; N]) -> [i64; N] {
        let square = |c: CellPos| (c.x.div_euclid(16), c.z.div_euclid(16));
        if at.iter().all(|&c| square(c) == square(cell)) {
            let nodes = self.nodes(cell);
            return at.map(|c| nodes.height_units(c));
        }
        at.map(|c| self.height_units(c))
    }

    /// The four nodes round `cell`'s centre, and round every other's in its 16 by 16: a fine cell's centre is (2x + 1)/16 m east, which is (2x + 1)/32 of
    /// the nodes' 2 m.
    pub(crate) fn nodes(&self, cell: CellPos) -> Nodes {
        let (i, j) = ((2 * cell.x + 1).div_euclid(32), (2 * cell.z + 1).div_euclid(32));
        let round = [(0, 0), (1, 0), (0, 1), (1, 1)];
        let side = MACRO_CELLS_PER_TILE;
        let (x, z) = (i.rem_euclid(side), j.rem_euclid(side));
        if x + 1 < side && z + 1 < side {
            // All four in one tile, looked up once.
            let Some(tile) = self.tiles.get(TileKey::at(i.div_euclid(side), j.div_euclid(side))) else {
                return Nodes([i64::from(self.base.elevation_mm); 4]);
            };
            let high = |(di, dj)| i64::from(tile.cell(x + di, z + dj).unwrap_or(&self.base).elevation_mm);
            return Nodes(round.map(high));
        }
        Nodes(round.map(|(di, dj)| i64::from(self.node(i + di, j + dj).elevation_mm)))
    }
}

/// The heights of the four nodes round a square of 16 by 16 fine cells, north-west, north-east, south-west, south-east, mm.
#[derive(Clone, Copy)]
pub(crate) struct Nodes([i64; 4]);

impl Nodes {
    /// The ground's height at the centre of `cell`, one of theirs, in 40 µm units ([`MacroMap::height_units`]).
    pub(crate) fn height_units(self, cell: CellPos) -> i64 {
        let (fx, fz) = ((2 * cell.x + 1).rem_euclid(32), (2 * cell.z + 1).rem_euclid(32));
        let [nw, ne, sw, se] = self.0;
        let sum = (32 - fx) * (32 - fz) * nw + fx * (32 - fz) * ne + (32 - fx) * fz * sw + fx * fz * se;
        (sum * UNITS_PER_MM).div_euclid(1024)
    }

    /// No cell of theirs lies lower than this, 40 µm units.
    pub(crate) fn lowest(self) -> i64 {
        self.0.into_iter().min().unwrap_or(0) * UNITS_PER_MM
    }

    /// The same at one cell after another east from `cell`, all of them theirs.
    pub(crate) fn heights_from(self, cell: CellPos) -> impl Iterator<Item = i64> {
        let (fx, fz) = ((2 * cell.x + 1).rem_euclid(32), (2 * cell.z + 1).rem_euclid(32));
        let [nw, ne, sw, se] = self.0;
        let (west, east) = ((32 - fz) * nw + fz * sw, (32 - fz) * ne + fz * se);
        // It rises by the same whole number from each to the next.
        let first = ((32 - fx) * west + fx * east) * UNITS_PER_MM;
        let more = 2 * (east - west) * UNITS_PER_MM;
        (0..).map(move |n| (first + n * more).div_euclid(1024))
    }
}
