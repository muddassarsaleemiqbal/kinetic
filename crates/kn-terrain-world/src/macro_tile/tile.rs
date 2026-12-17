//! One macro tile.

/// Macro cells along a tile's side: 128 cells of 2 m, 256 m.
pub const MACRO_CELLS_PER_TILE: i64 = 128;

/// The area of a tile in macro cells.
const AREA: usize = 128 * 128;

/// One macro cell (8 bytes, `terrain.md` §2.4).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct MacroCell {
    /// The ground's height at the cell's north-west node, in millimetres.
    pub elevation_mm: i32,
    /// The strata profile under it, in the tile's palette.
    pub strata: u16,
    /// Its moisture before weather, `0..=255` for `0..=1`.
    pub base_moisture: u8,
    /// Road overlay, tunnel portal and water mask bits.
    pub flags: u8,
}

/// 128 × 128 macro cells.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MacroTile {
    cells: Vec<MacroCell>,
}

impl MacroTile {
    /// A tile of one cell value everywhere.
    #[must_use]
    pub fn filled(cell: MacroCell) -> Self {
        Self { cells: vec![cell; AREA] }
    }

    /// The cell at local `i` (east), `j` (south), each `0..128`.
    #[must_use]
    pub fn cell(&self, i: i64, j: i64) -> Option<&MacroCell> {
        self.cells.get(index(i, j)?)
    }

    /// The cell at local `i`, `j`, to change.
    pub fn cell_mut(&mut self, i: i64, j: i64) -> Option<&mut MacroCell> {
        self.cells.get_mut(index(i, j)?)
    }
}

/// The row-by-row index of local `i`, `j`, where both are inside the tile.
fn index(i: i64, j: i64) -> Option<usize> {
    let side = MACRO_CELLS_PER_TILE;
    ((0..side).contains(&i) && (0..side).contains(&j)).then(|| usize::try_from(j * side + i).ok()).flatten()
}
