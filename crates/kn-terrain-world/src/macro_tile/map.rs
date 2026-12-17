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

    /// The ground's height at a fine cell's centre, in 40 µm units: the four surrounding nodes interpolated
    /// bilinearly in exact integers and rounded down, so every machine gives the same number.
    #[must_use]
    pub fn height_units(&self, cell: CellPos) -> i64 {
        // A fine cell's centre is (2x + 1)/16 m east, which is (2x + 1)/32 of the 2 m node spacing.
        let (ux, uz) = (2 * cell.x + 1, 2 * cell.z + 1);
        let (i, fx) = (ux.div_euclid(32), ux.rem_euclid(32));
        let (j, fz) = (uz.div_euclid(32), uz.rem_euclid(32));
        let e = |di: i64, dj: i64| i64::from(self.node(i + di, j + dj).elevation_mm);
        let sum =
            (32 - fx) * (32 - fz) * e(0, 0) + fx * (32 - fz) * e(1, 0) + (32 - fx) * fz * e(0, 1) + fx * fz * e(1, 1);
        (sum * UNITS_PER_MM).div_euclid(1024)
    }
}
