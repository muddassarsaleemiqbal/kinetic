//! The terrain state and its plain reads and writes.

use std::sync::Arc;

use kn_terrain_soil::{Condition, Ledger, SoilKind};
use kn_units::Meters;

use crate::cave::Stir;
use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PATCH_CELLS, PatchKey, UNIT};
use crate::directory::Directory;
use crate::loose::LooseBlock;
use crate::macro_tile::MacroMap;
use crate::patch::FinePatch;
use crate::relax::{floor_u64, loose_units};
use crate::strata::Strata;

/// How far around a change the neighbouring patches are made: 0.5 m, four cells, so a patch's edge never meets
/// unmade ground mid-change and the surface never cracks (`terrain.md` §2.5, seam-free stitching).
pub(super) const SEAM: i64 = 4;

/// The terrain.
#[derive(Clone, Debug, PartialEq)]
pub struct World {
    /// Shared with the pieces of it that are lent out ([`Self::apart`]).
    pub(crate) ground: Arc<MacroMap>,
    pub(crate) patches: Directory<PatchKey, FinePatch>,
    pub(crate) loose: Directory<BlockKey, LooseBlock>,
    /// The blocks to relax on the next pass, in key order.
    pub(crate) active: Vec<BlockKey>,
    /// The patches something has touched since the terrain last took this list: anything that changes a patch's soil,
    /// water, frost or snow adds it, and the terrain takes it to know whose weather must be read again
    /// (`docs/decisions.md` §1651). A piece lent to a thread keeps its own, which [`Self::take_back`] takes over.
    pub(crate) weather_stirred: Vec<PatchKey>,
    /// What has been stirred in the ground since its faces were last checked for caving, by patch.
    pub(crate) unstable: Directory<PatchKey, Stir>,
    /// Soil in the air, in number order.
    pub(crate) parcels: Vec<crate::parcel::Parcel>,
    /// The next parcel's number.
    pub(crate) next_parcel: u64,
    /// Mean ground changes baked onto macro cells, for the far view.
    pub(crate) baked: crate::bake::BakedLayer,
    /// Ticks a cell could not hold (a cell holds 2,684 kg of one kind at most, 89.5 m of loose gravel on one
    /// column): kept here so the total never changes; zero on any real site.
    pub(crate) overflow: Ledger,
    /// The regions put away (`terrain.md` §2.5, streaming).
    pub(crate) stowed: Directory<crate::save::RegionKey, crate::stow::Stowed>,
    /// Regions brought back because a change reached into them while away, for the caller's weather catch-up.
    pub(crate) strays: Vec<(crate::save::RegionKey, u64)>,
    /// The plates standing in the ground, as what holds them set them for the coming pass: not part of a save.
    pub(crate) shores: Vec<crate::cave::Shore>,
    /// The height of the water table under each patch that has one, in key order, as what keeps the ground water sets it.
    pub(crate) tables: Vec<(PatchKey, Meters)>,
    /// What stands over the ground and keeps the weather off it, as what built it sets it.
    pub(crate) roofs: Vec<super::Roof>,
    /// What throws its shadow on the ground.
    pub(crate) casters: Vec<super::Caster>,
}

impl World {
    /// Terrain over `ground`, untouched.
    #[must_use]
    pub fn new(ground: MacroMap) -> Self {
        Self::over(Arc::new(ground))
    }

    /// The same over a macro ground others may stand on too.
    pub(crate) fn over(ground: Arc<MacroMap>) -> Self {
        Self {
            ground,
            patches: Directory::new(),
            loose: Directory::new(),
            active: Vec::new(),
            weather_stirred: Vec::new(),
            unstable: Directory::new(),
            parcels: Vec::new(),
            next_parcel: 0,
            baked: crate::bake::BakedLayer::default(),
            overflow: Ledger::new(),
            stowed: Directory::new(),
            strays: Vec::new(),
            shores: Vec::new(),
            tables: Vec::new(),
            roofs: Vec::new(),
            casters: Vec::new(),
        }
    }

    /// The macro ground.
    #[must_use]
    pub fn ground(&self) -> &MacroMap {
        &self.ground
    }

    /// The fine patches made so far.
    #[must_use]
    pub fn patch_count(&self) -> usize {
        self.patches.len()
    }

    /// The loose blocks that hold soil.
    #[must_use]
    pub fn block_count(&self) -> usize {
        self.loose.len()
    }

    /// The blocks waiting to settle.
    #[must_use]
    pub fn active_count(&self) -> usize {
        self.active.len()
    }

    /// The solid ground's height at `cell`, its fill's top where it has any, in 40 µm units: the patch's bank where one is made, the macro ground
    /// otherwise (the two agree until the ground is changed).
    #[must_use]
    pub fn solid_units(&self, cell: CellPos) -> i64 {
        self.patches
            .get(PatchKey::of(cell))
            .and_then(|p| p.bank(cell))
            .map_or_else(|| self.ground.height_units(cell), i64::from)
    }

    /// The macro ground's height at `cell`, in 40 µm units (where the strata are measured from).
    #[must_use]
    pub fn original_units(&self, cell: CellPos) -> i64 {
        self.patches
            .get(PatchKey::of(cell))
            .and_then(|p| p.original(cell))
            .map_or_else(|| self.ground.height_units(cell), i64::from)
    }

    /// The strata under `cell`.
    #[must_use]
    pub fn strata(&self, cell: CellPos) -> Option<&Strata> {
        let index = self.patches.get(PatchKey::of(cell)).and_then(|p| p.strata(cell));
        self.ground.strata(index.unwrap_or_else(|| self.ground.strata_index(cell)))
    }

    /// The moisture byte at `cell` (`0..=255` for saturation `0..=1`): its patch's where one is made, else the
    /// macro ground's before weather.
    #[must_use]
    pub fn moisture(&self, cell: CellPos) -> u8 {
        self.patches
            .get(PatchKey::of(cell))
            .and_then(|p| p.moisture_frost(cell))
            .map_or_else(|| self.ground.base_moisture(cell), |(m, _)| m)
    }

    /// How deep open water stands over `cell`, m.
    #[must_use]
    pub fn flooded(&self, cell: CellPos) -> f64 {
        self.patches.get(PatchKey::of(cell)).map_or(0.0, |p| f64::from(p.flood_mm(cell)) * 1e-3)
    }

    /// How far up from `cell` a bank beside it is soaked through by the open water that stands there, or has left the ground full, m.
    #[must_use]
    pub fn soaked(&self, cell: CellPos) -> f64 {
        self.patches.get(PatchKey::of(cell)).map_or(0.0, |p| f64::from(p.soaked_mm(cell)) * 1e-3)
    }

    /// Lays open water `mm` deep on each cell of the made patch `key`, row by row, none over all of it for an empty
    /// `depths`: what it covers fills with water, and the faces about whatever it has newly covered or left, or whose
    /// depth it has changed by a tenth of a metre, are checked for caving.
    pub fn flood(&mut self, key: PatchKey, depths: Vec<u16>) {
        let Some(patch) = self.patches.get_mut(key) else { return };
        let depths = if depths.iter().all(|&mm| mm == 0) { Vec::new() } else { depths };
        if patch.flood_mm.is_empty() && depths.is_empty() {
            return;
        }
        let o = key.origin();
        let mut moved = Vec::new();
        for z in 0..PATCH_CELLS {
            for x in 0..PATCH_CELLS {
                let cell = CellPos::new(o.x + x, o.z + z);
                let (was, now) = (patch.flood_mm(cell), depths.get(cell.in_patch()).copied().unwrap_or(0));
                if now > 0
                    && let Some((_, frost)) = patch.moisture_frost(cell)
                {
                    patch.set_moisture_frost(cell, u8::MAX, frost);
                    patch.soak(cell, now.max(patch.soaked_mm(cell)));
                }
                if (was == 0) != (now == 0) || was / 100 != now / 100 {
                    moved.push(cell);
                }
            }
        }
        patch.flood_mm = depths;
        for cell in moved {
            self.shaken(cell);
        }
    }

    /// How wet the ground at `cell` is and where the frost in it lies. The frozen ground is as far under freezing as half its surface is, the
    /// middle of the straight line from there down to the frost's foot; under a thawed top, or where the weather has given no temperature, a
    /// kelvin.
    #[must_use]
    pub fn condition(&self, cell: CellPos) -> Condition {
        self.spot(cell).condition()
    }

    /// Every made patch, in key order.
    #[must_use]
    pub fn patch_keys(&self) -> Vec<PatchKey> {
        self.patches.keys().collect()
    }

    /// The patch `key`, where it is made.
    #[must_use]
    pub fn patch(&self, key: PatchKey) -> Option<&FinePatch> {
        self.patches.get(key)
    }

    /// The patch `key`, to change its cell state (moisture, frost), where it is made. A bank change goes through
    /// [`Self::set_bank`], which wakes what it touches.
    pub fn patch_mut(&mut self, key: PatchKey) -> Option<&mut FinePatch> {
        if self.patches.contains(key) {
            self.weather_stir(key);
        }
        self.patches.get_mut(key)
    }

    /// The patches waiting for a caving check.
    #[must_use]
    pub fn unstable_count(&self) -> usize {
        self.unstable.len()
    }

    /// Sets the bank at `cell` to `units` (a tool's cut or fill; the tool keeps the soil's mass, as
    /// [`Self::cut_ticks`] counts it), and marks the faces around it for a caving check and the loose soil on it to
    /// settle. Lowered, it loses its fill first; raised, its native bank rises under its fill. It stands there unpressed
    /// ([`Self::dug_units`]), and lowered it remembers less of what pressed it ([`Self::bare`]).
    pub fn set_bank(&mut self, cell: CellPos, units: i32) {
        let (stood, kind) = (self.solid_units(cell), self.kind_at(cell, self.solid_units(cell)));
        self.stand_bank(cell, units);
        if i64::from(units) < stood {
            let same = self.kind_at(cell, i64::from(units)) == kind;
            self.bare(cell, same.then_some(stood - i64::from(units)));
        }
        self.stands(cell);
    }

    /// Records that the ground at `cell` stands where a tool or its own soil left it, unpressed: its native bank ([`Self::dug_units`]) and the
    /// fill on it ([`Self::laid_units`]).
    pub(crate) fn stands(&mut self, cell: CellPos) {
        let fill = self.fill_units(cell);
        let native = self.solid_units(cell) - fill;
        let dug = i32::try_from((self.original_units(cell) - native).max(0)).unwrap_or(i32::MAX);
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.set_dug(cell, dug);
            p.set_laid(cell, i32::try_from(fill).unwrap_or(i32::MAX));
        }
    }

    /// How thick the fill at `cell` stood when it was last laid, tilled or cut, in 40 µm units: a contact has packed it since where it stands
    /// thinner, or pushed some of it out.
    #[must_use]
    pub fn laid_units(&self, cell: CellPos) -> i64 {
        self.patches.get(PatchKey::of(cell)).map_or(0, |p| i64::from(p.laid(cell)))
    }

    /// How far under the macro ground the native bank at `cell` stood when it was last cut, or caved, or laid, in 40 µm units:
    /// where it stands lower now, a contact has pressed it there ([`Self::press`]).
    #[must_use]
    pub fn dug_units(&self, cell: CellPos) -> i64 {
        self.patches.get(PatchKey::of(cell)).map_or(0, |p| i64::from(p.dug(cell)))
    }

    /// [`Self::set_bank`], but the bank has been pressed there.
    pub(crate) fn stand_bank(&mut self, cell: CellPos, units: i32) {
        self.make_near(cell);
        let lower = self.solid_units(cell) - i64::from(units);
        if lower > 0 && !self.fill(cell).is_empty() {
            let (_, left) = self.fill_cut(cell, lower);
            self.set_fill(cell, left);
        }
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.set_bank(cell, units);
        }
        self.shaken(cell);
    }

    /// What a cut of up to `units` at `cell` would take: how far the bank can go down before bedrock, and the ticks of
    /// each kind that come out, the fill's first (a unit of bank at a whole density `ρ` weighs exactly `ρ` ticks;
    /// `terrain.md` §2.4).
    /// `None` where nothing would come out: no strata, bedrock reached, or a count past an integer.
    #[must_use]
    pub fn cut_ticks(&self, cell: CellPos, units: i64) -> Option<(i64, [u64; 8])> {
        let strata = self.strata(cell)?;
        let fill = self.fill_units(cell);
        let depth = self.original_units(cell) - (self.solid_units(cell) - fill);
        let lower = units.min(fill + strata.soil_depth() - depth).max(0);
        if lower == 0 {
            return None;
        }
        let mut ticks = strata.ticks(depth, lower - fill.min(lower))?;
        if fill > 0 {
            for (t, n) in ticks.iter_mut().zip(self.fill_cut(cell, lower).0) {
                *t = t.checked_add(n)?;
            }
        }
        Some((lower, ticks))
    }

    /// The native bank dug out below the macro ground, over every made patch and every region put away, by kind, to the
    /// tick: what the ground has lost to cuts and caving, worked out from the ground itself. A cell raised above the
    /// macro ground counts nothing.
    /// `None` where a count passes an integer.
    #[must_use]
    pub fn dug(&self) -> Option<Ledger> {
        let mut sum = self.dug_in(None)?;
        let (mut away, _) = self.stowed_soil();
        sum.absorb(&mut away).then_some(sum)
    }

    /// Has all of patch `key`, if it is made, checked for caving.
    pub(crate) fn unsettle(&mut self, key: PatchKey) {
        if self.patches.contains(key)
            && let Some(stir) = self.unstable.get_or_insert_with(key, Stir::default)
        {
            stir.weaken();
        }
    }

    /// Has the faces that can see `cell` checked for caving, for what stands on it has gone lower, or its water is another.
    pub(crate) fn sunk(&mut self, cell: CellPos) {
        if let Some(stir) = self.unstable.get_or_insert_with(PatchKey::of(cell), Stir::default) {
            stir.move_at(cell);
        }
    }

    /// [`Self::sunk`] of each of the `cells` of block `key`, a bit each, row by row.
    pub(crate) fn sunk_in(&mut self, key: BlockKey, cells: &[u64; 4]) {
        let corner = key.origin();
        if *cells != [0; 4]
            && let Some(stir) = self.unstable.get_or_insert_with(PatchKey::of(corner), Stir::default)
        {
            stir.move_block(corner, cells);
        }
    }

    /// [`Self::sunk`], and wakes the loose soil around `cell`.
    pub(crate) fn shaken(&mut self, cell: CellPos) {
        self.sunk(cell);
        self.wake_round(cell);
    }

    /// The loose soil at `cell`, in ticks per kind.
    #[must_use]
    pub fn loose_ticks(&self, cell: CellPos) -> [u32; 8] {
        self.loose.get(BlockKey::of(cell)).map_or([0; 8], |b| b.cell(cell.in_block()))
    }

    /// How high the loose soil at `cell` lies, in 40 µm units.
    pub(crate) fn loose_high(&self, cell: CellPos) -> f64 {
        self.loose.get(BlockKey::of(cell)).map_or(0.0, |b| b.units(cell.in_block()))
    }

    /// All the soil moved from where it lay: loose on the ground (in the regions put away too) and in the air, laid as
    /// fill, and any that could not be stored.
    #[must_use]
    pub fn total(&self) -> Ledger {
        let mut sum = self.overflow;
        for p in &self.parcels {
            let _ = sum.add(p.kind, u64::from(p.ticks));
        }
        let _ = sum.absorb(&mut self.moved_in(None));
        let (_, mut away) = self.stowed_soil();
        let _ = sum.absorb(&mut away);
        sum
    }

    /// Drops `ticks` of loose `kind` on `cell`: false, and nothing dropped, where the cell would pass what it can hold.
    pub fn deposit(&mut self, cell: CellPos, kind: SoilKind, ticks: u32) -> bool {
        self.make_near(cell);
        let key = BlockKey::of(cell);
        let Some(block) = self.loose.get_or_insert_with(key, LooseBlock::new) else {
            return false;
        };
        let i = cell.in_block();
        let mut value = block.cell(i);
        let Some(slot) = value.get_mut(kind.index()) else {
            return false;
        };
        let Some(sum) = slot.checked_add(ticks) else {
            return false;
        };
        *slot = sum;
        block.set_cell(i, value);
        self.wake_round(cell);
        true
    }

    /// Takes all the loose soil off `cell` and returns it, ticks per kind (a blade shoving it on), and wakes the soil
    /// round it.
    pub fn lift_loose(&mut self, cell: CellPos) -> [u32; 8] {
        let key = BlockKey::of(cell);
        let Some(block) = self.loose.get_mut(key) else { return [0; 8] };
        let i = cell.in_block();
        let out = block.cell(i);
        block.set_cell(i, [0; 8]);
        // A face may have leant on it.
        self.shaken(cell);
        out
    }

    /// Takes `part` (of 65,535) of the loose soil that stands over `floor` (40 µm units) off `cell`, every kind alike, and returns it, ticks
    /// per kind: a bucket's lip going through a heap at that height.
    pub fn scoop(&mut self, cell: CellPos, floor: i64, part: u16) -> [u32; 8] {
        let lies = self.loose_ticks(cell);
        let deep = loose_units(lies);
        let under = i32::try_from(floor - self.solid_units(cell)).map_or(0.0, f64::from);
        if deep <= 0.0 || under >= deep {
            return [0; 8];
        }
        let over = (1.0 - under.max(0.0) / deep) * f64::from(part) / f64::from(u16::MAX);
        let mut out = [0; 8];
        for ((kind, n), taken) in SoilKind::ALL.into_iter().zip(lies).zip(&mut out) {
            let ticks = floor_u64(f64::from(n) * over).and_then(|t| u32::try_from(t).ok()).unwrap_or(0);
            if ticks > 0 {
                *taken = self.take_loose(cell, kind, ticks);
            }
        }
        out
    }

    /// Takes the loose soil on `cell` that stands more than `leave` over the ground and returns it, ticks per kind (a
    /// blade's edge passing through a heap), waking the soil round it. The kinds lie mixed, so each gives the same share.
    pub fn skim_loose(&mut self, cell: CellPos, leave: Meters) -> [u32; 8] {
        let ticks = self.loose_ticks(cell);
        let (height, under) = (loose_units(ticks), leave.value() / UNIT.value());
        if under <= 0.0 || height <= 0.0 {
            return self.lift_loose(cell);
        }
        let over = 1.0 - under / height;
        if over <= 0.0 {
            return [0; 8];
        }
        let mut out = [0; 8];
        for ((slot, kind), n) in out.iter_mut().zip(SoilKind::ALL).zip(ticks) {
            *slot = self.take_loose(
                cell,
                kind,
                floor_u64(f64::from(n) * over).and_then(|n| u32::try_from(n).ok()).unwrap_or(0),
            );
        }
        out
    }

    /// Drops `ticks` of loose `kind` on `cell`, as much as the cell holds; the rest is kept in the overflow ledger,
    /// so no tick is lost.
    pub fn deposit_wide(&mut self, cell: CellPos, kind: SoilKind, ticks: u64) {
        if ticks == 0 {
            return;
        }
        let room = u64::from(u32::MAX - self.loose_ticks(cell).get(kind.index()).copied().unwrap_or(u32::MAX));
        let fits = ticks.min(room);
        let stored = u32::try_from(fits).is_ok_and(|n| self.deposit(cell, kind, n));
        let _ = self.overflow.add(kind, if stored { ticks - fits } else { ticks });
    }

    /// Drops the loose `ticks` of every kind on `cell` as [`Self::deposit_wide`] does each.
    pub fn deposit_all(&mut self, cell: CellPos, ticks: [u64; 8]) {
        if ticks == [0; 8] {
            return;
        }
        self.make_near(cell);
        let Some(block) = self.loose.get_or_insert_with(BlockKey::of(cell), LooseBlock::new) else {
            SoilKind::ALL.into_iter().zip(ticks).for_each(|(kind, n)| self.deposit_wide(cell, kind, n));
            return;
        };
        let mut held = block.cell(cell.in_block());
        for ((slot, n), kind) in held.iter_mut().zip(ticks).zip(SoilKind::ALL) {
            let sum = u64::from(*slot).saturating_add(n);
            *slot = u32::try_from(sum).unwrap_or(u32::MAX);
            let spill = sum - u64::from(*slot);
            if spill > 0 {
                let _ = self.overflow.add(kind, spill);
            }
        }
        block.set_cell(cell.in_block(), held);
        self.wake_round(cell);
    }

    /// Takes up to `ticks` of loose `kind` off `cell` and returns how many, waking the soil round it.
    pub fn take_loose(&mut self, cell: CellPos, kind: SoilKind, ticks: u32) -> u32 {
        let key = BlockKey::of(cell);
        let Some(block) = self.loose.get_mut(key) else { return 0 };
        let i = cell.in_block();
        let mut held = block.cell(i);
        let Some(slot) = held.get_mut(kind.index()) else { return 0 };
        let taken = ticks.min(*slot);
        if taken > 0 {
            *slot -= taken;
            block.set_cell(i, held);
            self.shaken(cell);
        }
        taken
    }

    /// Makes the fine patch `key`, where it is not.
    pub fn make(&mut self, key: PatchKey) {
        if self.patches.contains(key) {
            return;
        }
        self.weather_stirred.push(key);
        if !self.stowed.is_empty() {
            self.fetch(key);
        }
        let ground = &self.ground;
        let _ = self.patches.get_or_insert_with(key, || FinePatch::from_macro(key, ground));
    }

    /// Makes the fine patches within the seam distance of `cell`.
    pub(crate) fn make_near(&mut self, cell: CellPos) {
        // One patch for most cells, and four at most: the seam is far narrower than a patch.
        let [(west, north), (east, south)] =
            [-SEAM, SEAM].map(|n| ((cell.x + n).div_euclid(PATCH_CELLS), (cell.z + n).div_euclid(PATCH_CELLS)));
        for z in north..=south {
            for x in west..=east {
                self.make(PatchKey::at(x, z));
            }
        }
    }

    /// Wakes the loose soil that `cell`, or a cell next to it, lies in for the next pass: soil moves by how high its neighbours stand.
    pub(crate) fn wake_round(&mut self, cell: CellPos) {
        let [(west, north), (east, south)] =
            [-1, 1].map(|n| ((cell.x + n).div_euclid(BLOCK_CELLS), (cell.z + n).div_euclid(BLOCK_CELLS)));
        for z in north..=south {
            for x in west..=east {
                self.wake(BlockKey::at(x, z));
            }
        }
    }

    /// Has patch `key`'s weather read again on its next turn: it is added to [`Self::weather_stirred`], which the
    /// terrain takes (`docs/decisions.md` §1651).
    pub(crate) fn weather_stir(&mut self, key: PatchKey) {
        self.weather_stirred.push(key);
    }

    /// The patches waiting for a caving check, which is to say those something has lately moved soil on or beside.
    pub fn unstable_patches(&self) -> impl Iterator<Item = PatchKey> + '_ {
        self.unstable.keys()
    }

    /// The patches holding a block of loose soil that is still moving.
    pub fn active_patches(&self) -> impl Iterator<Item = PatchKey> + '_ {
        self.active.iter().map(|key| PatchKey::of(key.origin()))
    }

    /// The patches stirred since this was last called, in ascending order and each once.
    pub fn take_weather_stirred(&mut self) -> Vec<PatchKey> {
        let mut out = core::mem::take(&mut self.weather_stirred);
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Wakes the loose soil of block `key` for the next pass.
    pub(crate) fn wake(&mut self, key: BlockKey) {
        if self.loose.contains(key)
            && let Err(at) = self.active.binary_search(&key)
        {
            self.active.insert(at, key);
        }
    }
}
