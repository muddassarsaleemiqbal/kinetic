//! The water table under the ground, patch by patch, as what keeps the ground water sets it (`kn_couple_terrain::Groundwater`).

use kn_units::{Meters, PascalsPerMeter};

use super::World;
use crate::cave::GRAVITY;
use crate::coord::{CellPos, PatchKey};

/// How far a patch's table moves before its faces are looked at again, m.
const NOTICED: f64 = 0.01;
/// Water's density, kg/m³.
const WATER: f64 = 1_000.0;

impl World {
    /// Sets the height the water table stands at under each patch of `tables`, in key order, and under no other from now on. A
    /// table is kept to the centimetre, and the faces of a patch it moves under are looked at again.
    pub fn set_tables(&mut self, mut tables: Vec<(PatchKey, Meters)>) {
        let mut moved = Vec::new();
        for (key, height) in &mut tables {
            match self.under(*key) {
                Some(was) if (was - *height).value().abs() < NOTICED => *height = was,
                _ => moved.push(*key),
            }
        }
        moved.extend(self.tables.iter().map(|t| t.0).filter(|k| tables.binary_search_by_key(k, |t| t.0).is_err()));
        self.tables = tables;
        for key in moved {
            self.unsettle(key);
        }
    }

    /// The height of the water table under `cell`; none where nothing keeps one.
    #[must_use]
    pub fn table(&self, cell: CellPos) -> Option<Meters> {
        if self.tables.is_empty() { None } else { self.under(PatchKey::of(cell)) }
    }

    pub(super) fn under(&self, key: PatchKey) -> Option<Meters> {
        let at = self.tables.binary_search_by_key(&key, |t| t.0).ok()?;
        self.tables.get(at).map(|t| t.1)
    }

    /// The share of its friction that the soil behind a face from `toe`, `high` metres up to `crest`, holds by, with the water that seeps
    /// out of it: `1 − r_u`, where the pore pressure ratio is `r_u = γ_w h_w / (γ H)` for a table `h_w` over the water at the face's foot (A. W. Bishop and N. Morgenstern,
    /// "Stability coefficients for earth slopes", *Géotechnique* 10(4), 1960). Sand of `γ = 2 γ_w` that seeps from top to toe stands at half its
    /// slope, and a pit full to the table is held as a dry one is.
    pub(crate) fn dry_share(&self, [crest, toe]: [CellPos; 2], high: f64, unit_weight: PascalsPerMeter) -> f64 {
        let Some(table) = self.table(crest) else { return 1.0 };
        let stands =
            self.patch(PatchKey::of(toe)).and_then(|p| p.puddle_nm(toe)).map_or(0.0, |nm| f64::from(nm) * 1e-9)
                + self.flooded(toe);
        let head = (table.value() - self.surface(toe) - stands).clamp(0.0, high);
        1.0 - WATER * GRAVITY * head / (unit_weight.value() * high.max(1e-3))
    }
}
