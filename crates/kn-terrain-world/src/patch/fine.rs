//! One fine patch.

use crate::coord::{CellPos, PATCH_CELLS, PatchKey};
use crate::macro_tile::MacroMap;

/// Cells in a patch: 32 × 32.
pub const PATCH_AREA: usize = 1024;

/// A 4 m square of deformable ground (`terrain.md` §2.4).
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct FinePatch {
    /// The ground as the macro map gave it, in 40 µm units: cached, never saved (it is the macro map's).
    pub(crate) original: Vec<i32>,
    /// The ground in place now, in 40 µm units.
    pub(crate) bank: Vec<i32>,
    /// Pre-consolidation state, on the log scale of `terrain.md` §2.4.
    pub(crate) compaction: Vec<u16>,
    /// Moisture in the high byte, frozen depth in centimetres in the low byte.
    pub(crate) moisture_frost: Vec<u16>,
    /// Snow depth, in millimetres.
    pub(crate) snow_mm: Vec<u16>,
    /// Snow density, `0..=255` for 50..=900 kg/m³.
    pub(crate) snow_density: Vec<u8>,
    /// Standing water, in millimetres.
    pub(crate) puddle_mm: Vec<u8>,
    /// The strata profile of each cell, in the macro map's palette (a `u16` rather than the design's `u8` into a
    /// per-tile palette: one palette for the map, 1 KiB more a patch).
    pub(crate) strata: Vec<u16>,
}

impl FinePatch {
    /// The patch `key`, as the macro ground has it.
    #[must_use]
    pub fn from_macro(key: PatchKey, ground: &MacroMap) -> Self {
        let o = key.origin();
        let mut original = Vec::with_capacity(PATCH_AREA);
        let mut strata = Vec::with_capacity(PATCH_AREA);
        for z in 0..PATCH_CELLS {
            for x in 0..PATCH_CELLS {
                let cell = CellPos::new(o.x + x, o.z + z);
                let h = ground.height_units(cell);
                original.push(i32::try_from(h).unwrap_or(if h < 0 { i32::MIN } else { i32::MAX }));
                strata.push(ground.strata_index(cell));
            }
        }
        Self {
            bank: original.clone(),
            original,
            compaction: vec![0; PATCH_AREA],
            moisture_frost: vec![0; PATCH_AREA],
            snow_mm: vec![0; PATCH_AREA],
            snow_density: vec![0; PATCH_AREA],
            puddle_mm: vec![0; PATCH_AREA],
            strata,
        }
    }

    /// The bank's height at `cell` (in this patch), in 40 µm units.
    #[must_use]
    pub fn bank(&self, cell: CellPos) -> Option<i32> {
        self.bank.get(cell.in_patch()).copied()
    }

    /// Sets the bank's height at `cell`.
    pub fn set_bank(&mut self, cell: CellPos, units: i32) {
        if let Some(b) = self.bank.get_mut(cell.in_patch()) {
            *b = units;
        }
    }

    /// The macro ground's height at `cell`, in 40 µm units.
    #[must_use]
    pub fn original(&self, cell: CellPos) -> Option<i32> {
        self.original.get(cell.in_patch()).copied()
    }

    /// Whether nothing in it differs from the macro ground it was made from (`strata` given per cell, as made).
    #[must_use]
    pub fn untouched(&self, strata: &[u16]) -> bool {
        self.bank == self.original
            && self.strata == strata
            && [&self.compaction, &self.moisture_frost, &self.snow_mm].iter().all(|v| v.iter().all(|&x| x == 0))
            && [&self.snow_density, &self.puddle_mm].iter().all(|v| v.iter().all(|&x| x == 0))
    }

    /// The strata profile at `cell`, in the macro map's palette.
    #[must_use]
    pub fn strata(&self, cell: CellPos) -> Option<u16> {
        self.strata.get(cell.in_patch()).copied()
    }

    /// Every cell's bank, row by row.
    #[must_use]
    pub fn banks(&self) -> &[i32] {
        &self.bank
    }

    /// Every cell's macro height, row by row.
    #[must_use]
    pub fn originals(&self) -> &[i32] {
        &self.original
    }
}
