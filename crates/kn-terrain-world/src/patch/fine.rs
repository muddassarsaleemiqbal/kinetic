//! One fine patch.

use super::depths::Depths;
use super::road::RoadFilm;
use super::snow::SnowCover;
use crate::coord::{CellPos, PATCH_CELLS, PatchKey};
use crate::fill::Fill;
use crate::macro_tile::MacroMap;
use kn_terrain_soil::SoilKind;

/// The deepest standing water a cell holds, in nanometres: 4.29 m, so a flooded pit is a pit full of puddles.
pub const PUDDLE_MAX_NM: u32 = u32::MAX;

/// A 40 µm unit of height in nanometres.
const UNIT_NM: i64 = 40_000;

/// Cells in a patch: 32 × 32.
pub const PATCH_AREA: usize = 1024;
/// Along one side of it.
const SIDE: usize = 32;

/// A 4 m square of deformable ground (`terrain.md` §2.4).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct FinePatch {
    /// The ground as the macro map gave it, in 40 µm units: cached, never saved (it is the macro map's).
    pub(crate) original: Vec<i32>,
    /// The ground in place now, in 40 µm units.
    pub(crate) bank: Vec<i32>,
    /// Soil laid on the native bank and standing as ground, its top the `bank`'s (`terrain.md` §2.4).
    pub(crate) fill: Fill,
    /// How far under the macro ground each cell's native bank stood when something last cut or laid it, in 40 µm units, by
    /// the cell's place, where it stood under it: what lies lower was pressed there (`docs/decisions.md` §663).
    pub(crate) dug: Vec<(u16, i32)>,
    /// How thick each cell's fill stood when it was last laid, tilled or cut, in 40 µm units, by the cell's place: what a contact has since packed
    /// of it or pushed out of it leaves this as it is (`docs/decisions.md` §1123).
    pub(crate) laid: Vec<(u16, i32)>,
    /// Pre-consolidation state, on the log scale of `terrain.md` §2.4.
    pub(crate) compaction: Vec<u32>,
    /// Moisture in the high byte, frozen depth in centimetres in the low byte.
    pub(crate) moisture_frost: Vec<u16>,
    /// What those are too coarse to keep, empty until the weather first wets, dries or freezes the patch.
    pub(crate) depths: Vec<Depths>,
    /// Snow depth, in millimetres.
    pub(crate) snow_mm: Vec<u16>,
    /// Snow density, `0..=255` for 50..=900 kg/m³.
    pub(crate) snow_density: Vec<u8>,
    /// How polished each cell's snow is: empty until a tyre has polished any.
    pub(crate) snow_glaze: Vec<u8>,
    /// Standing water, in nanometres, up to [`PUDDLE_MAX_NM`] (the design's `u8` millimetres cannot hold the
    /// 28 nm that a second of drizzle at 0.1 mm/h adds, so light rain would never pool; `decisions.md` §130).
    pub(crate) puddle_nm: Vec<u32>,
    /// The strata profile of each cell, in the macro map's palette (a `u16` rather than the design's `u8` into a
    /// per-tile palette: one palette for the map, 1 KiB more a patch).
    pub(crate) strata: Vec<u16>,
    /// The weather's film on its hard ground: the weather's state, so not in a region's delta.
    #[serde(skip)]
    pub(crate) road: RoadFilm,
    /// How deep a sea, a lake or a river stands over each cell, in millimetres; empty where none does. The open water's
    /// state, laid every second, so not in a region's delta.
    #[serde(skip)]
    pub(crate) flood_mm: Vec<u16>,
    /// The deepest open water that stood over each cell since the ground there was last short of full, in millimetres: what the banks beside
    /// it are soaked up to. Empty until some does.
    pub(crate) soaked_mm: Vec<u16>,
}

impl FinePatch {
    /// The patch `key`, as the macro ground has it: its heights, strata and moisture before weather.
    #[must_use]
    pub fn from_macro(key: PatchKey, ground: &MacroMap) -> Self {
        let o = key.origin();
        let mut original = Vec::with_capacity(PATCH_AREA);
        let mut strata = Vec::with_capacity(PATCH_AREA);
        let mut moisture_frost = Vec::with_capacity(PATCH_AREA);
        let half = PATCH_CELLS / 2;
        for z in 0..PATCH_CELLS {
            for square in [0, half] {
                // The macro ground is read once for the 16 cells a square of its nodes covers.
                let first = CellPos::new(o.x + square, o.z + z);
                let (nodes, under) = (ground.nodes(first), (ground.strata_index(first), ground.base_moisture(first)));
                for x in 0..half {
                    let h = nodes.height_units(CellPos::new(first.x + x, first.z));
                    original.push(i32::try_from(h).unwrap_or(if h < 0 { i32::MIN } else { i32::MAX }));
                    strata.push(under.0);
                    moisture_frost.push(u16::from_be_bytes([under.1, 0]));
                }
            }
        }
        Self {
            bank: original.clone(),
            original,
            fill: Fill::default(),
            dug: Vec::new(),
            laid: Vec::new(),
            compaction: vec![0; PATCH_AREA],
            moisture_frost,
            depths: Vec::new(),
            snow_mm: vec![0; PATCH_AREA],
            snow_density: vec![0; PATCH_AREA],
            snow_glaze: Vec::new(),
            puddle_nm: vec![0; PATCH_AREA],
            strata,
            road: RoadFilm::default(),
            flood_mm: Vec::new(),
            soaked_mm: Vec::new(),
        }
    }

    /// The height of the ground in place at `cell` (in this patch), its fill's top where it has any, in 40 µm units.
    #[must_use]
    pub fn bank(&self, cell: CellPos) -> Option<i32> {
        self.bank.get(cell.in_patch()).copied()
    }

    /// Sets the bank's height at `cell`. The frost in it stays where it lies: what is dug or pressed off its top brings it nearer, and
    /// what is laid on buries it.
    pub fn set_bank(&mut self, cell: CellPos, units: i32) {
        let i = cell.in_patch();
        let Some(b) = self.bank.get_mut(i) else { return };
        let off = i64::from(core::mem::replace(b, units)) - i64::from(units);
        let Some(d) = self.depths.get(i).copied().filter(|d| d.frozen > 0 && off != 0) else { return };
        let now = |depth: u32| u32::try_from((i64::from(depth) - off * UNIT_NM).max(0)).unwrap_or(u32::MAX);
        let frozen = now(d.frozen);
        let thawed = if frozen > 0 { now(d.thawed) } else { 0 };
        let (moisture, _) = self.moisture_frost(cell).unwrap_or_default();
        self.set_ground(cell, moisture, Depths { frozen, thawed, ..d });
    }

    /// How far under the macro ground the native bank at `cell` stood when it was last cut or laid, in 40 µm units.
    #[must_use]
    pub fn dug(&self, cell: CellPos) -> i32 {
        read(&self.dug, cell)
    }

    /// How thick the fill at `cell` stood when it was last laid, tilled or cut, in 40 µm units.
    #[must_use]
    pub fn laid(&self, cell: CellPos) -> i32 {
        read(&self.laid, cell)
    }

    /// Records that the native bank at `cell` stands `units` under the macro ground, unpressed.
    pub(crate) fn set_dug(&mut self, cell: CellPos, units: i32) {
        keep(&mut self.dug, cell, units);
    }

    /// Records that the fill at `cell` stands `units` thick, unpressed.
    pub(crate) fn set_laid(&mut self, cell: CellPos, units: i32) {
        keep(&mut self.laid, cell, units);
    }

    /// The macro ground's height at `cell`, in 40 µm units.
    #[must_use]
    pub fn original(&self, cell: CellPos) -> Option<i32> {
        self.original.get(cell.in_patch()).copied()
    }

    /// [`Self::original`] of the cells west, east, north and south of its `at`th, which lies on no edge of it.
    pub(crate) fn originals_round(&self, at: usize) -> Option<[i32; 4]> {
        let get = |i: usize| self.original.get(i).copied();
        Some([get(at.checked_sub(1)?)?, get(at + 1)?, get(at.checked_sub(SIDE)?)?, get(at + SIDE)?])
    }

    /// Whether nothing in it differs from `made`, the patch as the macro ground makes it.
    #[must_use]
    pub fn untouched(&self, made: &Self) -> bool {
        self.bank == self.original
            && self.fill.is_empty()
            && self.dug.is_empty()
            && self.laid.is_empty()
            && self.strata == made.strata
            && self.moisture_frost == made.moisture_frost
            && self.depths.iter().all(|&d| d == Depths::default())
            && self.compaction.iter().all(|&x| x == 0)
            && self.snow_mm.iter().all(|&x| x == 0)
            && [&self.snow_density, &self.snow_glaze].iter().all(|v| v.iter().all(|&x| x == 0))
            && self.puddle_nm.iter().all(|&x| x == 0)
            && self.soaked_mm.iter().all(|&x| x == 0)
    }

    /// The strata profile at `cell`, in the macro map's palette.
    #[must_use]
    pub fn strata(&self, cell: CellPos) -> Option<u16> {
        self.strata.get(cell.in_patch()).copied()
    }

    /// The kinds of soil its cells' ground may be of over `ground`, whatever has been dug off them or laid on them: a bit for each, by [`SoilKind::index`].
    pub(crate) fn kinds(&self, ground: &MacroMap) -> u8 {
        let one = |kinds: u8, kind: SoilKind| kinds | 1 << kind.index();
        let mut kinds = self.fill.layers().map(|l| l.kind).fold(0, one);
        let mut last = None;
        for &index in &self.strata {
            if last != Some(index) {
                last = Some(index);
                kinds = ground.strata(index).into_iter().flat_map(|s| s.layers()).map(|l| l.0).fold(kinds, one);
            }
        }
        kinds
    }

    /// The moisture of its wettest cell.
    /// The lowest and the highest bank in it, in 40 µm units; none where it holds no cell.
    pub(crate) fn bank_range(&self) -> Option<[i32; 2]> {
        let low = self.bank.iter().copied().reduce(i32::min)?;
        let high = self.bank.iter().copied().reduce(i32::max)?;
        Some([low, high])
    }

    pub(crate) fn wettest(&self) -> u8 {
        self.moisture_frost.iter().fold(0, |most, &m| most.max(m)).to_be_bytes()[0]
    }

    /// The moisture byte (`0..=255` for saturation `0..=1`) and the frozen depth in centimetres at `cell`.
    #[must_use]
    pub fn moisture_frost(&self, cell: CellPos) -> Option<(u8, u8)> {
        self.moisture_frost.get(cell.in_patch()).map(|&v| {
            let [hi, lo] = v.to_be_bytes();
            (hi, lo)
        })
    }

    /// Sets the moisture byte and the frozen depth at `cell`.
    pub fn set_moisture_frost(&mut self, cell: CellPos, moisture: u8, frost_cm: u8) {
        if let Some(v) = self.moisture_frost.get_mut(cell.in_patch()) {
            *v = u16::from_be_bytes([moisture, frost_cm]);
        }
    }

    /// The water and frost in the ground at `cell` more finely than [`Self::moisture_frost`] has them.
    #[must_use]
    pub fn depths(&self, cell: CellPos) -> Depths {
        self.depths.get(cell.in_patch()).copied().unwrap_or_default()
    }

    /// Sets the water and frost in the ground at `cell`: its moisture byte, and the rest of it, whose frost the frost centimetres then follow.
    pub fn set_ground(&mut self, cell: CellPos, moisture: u8, depths: Depths) {
        if self.depths.is_empty() && depths != Depths::default() {
            self.depths = vec![Depths::default(); PATCH_AREA];
        }
        if let Some(d) = self.depths.get_mut(cell.in_patch()) {
            *d = depths;
        }
        self.set_moisture_frost(cell, moisture, depths.frost_cm());
    }

    /// The snowpack's depth at `cell`, in millimetres.
    #[must_use]
    pub fn snow_mm(&self, cell: CellPos) -> Option<u16> {
        self.snow_mm.get(cell.in_patch()).copied()
    }

    /// The snow cover at `cell`.
    #[must_use]
    pub fn snow(&self, cell: CellPos) -> Option<SnowCover> {
        let packing = self.snow_density.get(cell.in_patch()).copied()?;
        let glaze = self.snow_glaze.get(cell.in_patch()).copied().unwrap_or(0);
        Some(SnowCover { mm: self.snow_mm(cell)?, packing, glaze })
    }

    /// Lays `cover` at `cell` in place of what is there.
    pub fn set_snow(&mut self, cell: CellPos, cover: SnowCover) {
        let i = cell.in_patch();
        if let (Some(mm), Some(packing)) = (self.snow_mm.get_mut(i), self.snow_density.get_mut(i)) {
            (*mm, *packing) = (cover.mm, cover.packing);
        }
        if self.snow_glaze.is_empty() && cover.glaze > 0 {
            self.snow_glaze = vec![0; PATCH_AREA];
        }
        if let Some(glaze) = self.snow_glaze.get_mut(i) {
            *glaze = cover.glaze;
        }
    }

    /// The weather's film on the patch's hard ground.
    #[must_use]
    pub fn road(&self) -> RoadFilm {
        self.road
    }

    /// Sets the weather's film on the patch's hard ground.
    pub fn set_road(&mut self, road: RoadFilm) {
        self.road = road;
    }

    /// The compaction word at `cell`: its pre-consolidation pressure on the log scale of `terrain.md` §2.4.
    #[must_use]
    pub fn compaction(&self, cell: CellPos) -> Option<u32> {
        self.compaction.get(cell.in_patch()).copied()
    }

    /// Sets the compaction word at `cell`.
    pub fn set_compaction(&mut self, cell: CellPos, word: u32) {
        if let Some(v) = self.compaction.get_mut(cell.in_patch()) {
            *v = word;
        }
    }

    /// The standing water at `cell`, in nanometres.
    #[must_use]
    pub fn puddle_nm(&self, cell: CellPos) -> Option<u32> {
        self.puddle_nm.get(cell.in_patch()).copied()
    }

    /// How deep open water stands over `cell`, in millimetres.
    #[must_use]
    pub fn flood_mm(&self, cell: CellPos) -> u16 {
        self.flood_mm.get(cell.in_patch()).copied().unwrap_or(0)
    }

    /// How far up from `cell` the open water that stands there, or has left it full, has soaked a bank beside it, in millimetres.
    #[must_use]
    pub fn soaked_mm(&self, cell: CellPos) -> u16 {
        self.soaked_mm.get(cell.in_patch()).copied().unwrap_or(0)
    }

    /// Whether open water stands on none of its cells, nor has left any of them full.
    pub(crate) const fn is_dry(&self) -> bool {
        self.soaked_mm.is_empty()
    }

    /// Soaks what stands beside `cell` up to `mm`.
    pub(crate) fn soak(&mut self, cell: CellPos, mm: u16) {
        if self.soaked_mm.is_empty() && mm > 0 {
            self.soaked_mm = vec![0; PATCH_AREA];
        }
        if let Some(v) = self.soaked_mm.get_mut(cell.in_patch()) {
            *v = mm;
        }
    }

    /// The standing water on every cell, row by row, in nanometres.
    #[must_use]
    pub fn puddles(&self) -> &[u32] {
        &self.puddle_nm
    }

    /// Sets the standing water at `cell`, in nanometres.
    pub fn set_puddle_nm(&mut self, cell: CellPos, nm: u32) {
        if let Some(v) = self.puddle_nm.get_mut(cell.in_patch()) {
            *v = nm;
        }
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

/// The units kept for `cell` in `kept`, which is in order of the cells' places: none kept is nought.
fn read(kept: &[(u16, i32)], cell: CellPos) -> i32 {
    let place = u16::try_from(cell.in_patch()).unwrap_or(u16::MAX);
    let at = kept.binary_search_by_key(&place, |(c, _)| *c);
    at.ok().and_then(|k| kept.get(k)).map_or(0, |(_, units)| *units)
}

/// Keeps `units` for `cell` in `kept`: nothing where they are none.
fn keep(kept: &mut Vec<(u16, i32)>, cell: CellPos, units: i32) {
    let Ok(place) = u16::try_from(cell.in_patch()) else { return };
    match kept.binary_search_by_key(&place, |(c, _)| *c) {
        Ok(k) if units <= 0 => {
            kept.remove(k);
        }
        Ok(k) => {
            if let Some(d) = kept.get_mut(k) {
                d.1 = units;
            }
        }
        Err(k) if units > 0 => kept.insert(k, (place, units)),
        Err(_) => {}
    }
}
