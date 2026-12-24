//! What running water does to the ground between two steps (`air-water-hydro.md` §2.4): it stands on the cells, lifts soil
//! off their tops and lets it down again. `kn-couple-terrain`'s drainage calls these in its own fixed order.

use kn_terrain_soil::{SoilKind, TICK, ticks_in};
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, PatchKey};
use kn_units::{Kilograms, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds, floor_u64};

use super::run::Terrain;
use crate::weather::{nanometres, surface_kind};

/// How much bank running water may turn up in one go, in 40 µm units: 1 mm.
const TURNED: i64 = 25;

/// A depth in metres in whole millimetres, up to 65.5 m; none for a height above the water.
fn millimetres(depth: f64) -> u16 {
    floor_u64((depth * 1e3).clamp(0.0, f64::from(u16::MAX))).and_then(|n| u16::try_from(n).ok()).unwrap_or(0)
}

impl Terrain {
    /// Makes the fine patch `key`, where it is not: water stands only on made ground, and rain falls only there.
    pub fn make(&mut self, key: PatchKey) {
        self.reach(key);
        self.world.make(key);
    }

    /// Sets the water standing on `cell`, nm; false, and nothing set, where its patch is not made.
    pub fn set_water(&mut self, cell: CellPos, nm: u32) -> bool {
        self.reach(PatchKey::of(cell));
        let patch = self.world.patch_mut(PatchKey::of(cell));
        patch.map(|p| p.set_puddle_nm(cell, nm)).is_some()
    }

    /// Sets the water standing on every cell of the patch `key`, nm, row by row, as [`Self::set_water`] does on one.
    pub fn set_puddles(&mut self, key: PatchKey, nm: &[u32]) {
        self.reach(key);
        let Some(patch) = self.world.patch_mut(key).filter(|patch| patch.puddles() != nm) else { return };
        let o = key.origin();
        let cells = (0..PATCH_CELLS).flat_map(|z| (0..PATCH_CELLS).map(move |x| CellPos::new(o.x + x, o.z + z)));
        for (cell, &nm) in cells.zip(nm) {
            patch.set_puddle_nm(cell, nm);
        }
    }

    /// Melts up to `melt` off the loose snow lying on each cell of the patch `key`: a bank a blade threw up. Its water stands
    /// where it lay.
    pub fn thaw(&mut self, key: PatchKey, melt: KilogramsPerSquareMeter) {
        self.reach(key);
        let area = CELL.value() * CELL.value();
        let Some((most, _)) = ticks_in(Kilograms::new(melt.value() * area)) else { return };
        let most = u32::try_from(most).unwrap_or(u32::MAX);
        let origin = key.origin();
        for cell in
            (0..PATCH_CELLS).flat_map(|dz| (0..PATCH_CELLS).map(move |dx| CellPos::new(origin.x + dx, origin.z + dz)))
        {
            let taken = self.world.take_loose(cell, SoilKind::Snow, most);
            self.thawed += u64::from(taken);
            if taken > 0
                && let Some(patch) = self.world.patch_mut(key)
            {
                // A kilogram on a square metre stands a millimetre deep.
                let water = MetersPerSecond::new(f64::from(taken) * TICK.value() / area * 1e-3);
                let stood = patch.puddle_nm(cell).unwrap_or(0);
                patch.set_puddle_nm(cell, stood.saturating_add(nanometres(water, Seconds::new(1.0))));
            }
        }
    }

    /// The snow [`Self::thaw`] has melted so far, ticks: what the ground's account of its soil is short of it by.
    #[must_use]
    pub const fn thawed(&self) -> u64 {
        self.thawed
    }

    /// Lays open water, whose still surface stands at `level(x, z, ground)` where there is any, over every made patch: once a second,
    /// as the weather ticks. What it covers is soaked through, bears by its buoyant weight and caves from under its faces.
    pub fn flood(&mut self, level: impl Fn(Meters, Meters, Meters) -> Option<Meters>) {
        self.come_abreast();
        for key in self.world.patch_keys() {
            let o = key.origin();
            let mut depths = Vec::with_capacity(1024);
            for z in 0..PATCH_CELLS {
                for x in 0..PATCH_CELLS {
                    let cell = CellPos::new(o.x + x, o.z + z);
                    let at = |i: i64| Meters::new((f64::from(i32::try_from(i).unwrap_or(0)) + 0.5) * CELL.value());
                    let ground = self.world.surface(cell);
                    let level = level(at(cell.x), at(cell.z), Meters::new(ground));
                    let deep = level.map_or(0.0, |l| l.value() - ground);
                    depths.push(millimetres(deep));
                }
            }
            self.world.flood(key, depths);
        }
    }

    /// The soil on top of `cell` and how many ticks of it [`Self::wash`] can take at once; `None` on bedrock and on frozen
    /// ground.
    #[must_use]
    pub fn washable(&self, cell: CellPos) -> Option<(SoilKind, u32)> {
        if self.world.condition(cell).hard() {
            return None;
        }
        let kind = surface_kind(&self.world, cell)?;
        let loose = self.world.loose_ticks(cell);
        let lying = loose.get(kind.index()).copied().unwrap_or(0);
        // The bank gives where nothing of another kind lies on it.
        let bare = loose.iter().map(|&n| u64::from(n)).sum::<u64>() == u64::from(lying);
        let under = self.world.cut_ticks(cell, TURNED).filter(|_| bare);
        let bank = under.and_then(|(_, ticks)| ticks.get(kind.index()).copied()).unwrap_or(0);
        Some((kind, u32::try_from(u64::from(lying) + bank).unwrap_or(u32::MAX))).filter(|(_, n)| *n > 0)
    }

    /// Takes up to `ticks` of `kind` off the top of `cell` and returns how many: its loose soil first, then its bank, which
    /// comes up a whole 40 µm unit at a time, what is not taken of it left lying loose.
    pub fn wash(&mut self, cell: CellPos, kind: SoilKind, ticks: u32) -> u32 {
        self.reach(PatchKey::of(cell));
        let lying = self.world.loose_ticks(cell).get(kind.index()).copied().unwrap_or(0);
        if ticks > lying {
            self.turn_up(cell, kind, ticks);
        }
        self.world.take_loose(cell, kind, ticks)
    }

    /// Lets `ticks` of `kind` down on `cell`.
    pub fn settle(&mut self, cell: CellPos, kind: SoilKind, ticks: u32) {
        self.reach(PatchKey::of(cell));
        self.world.deposit_wide(cell, kind, u64::from(ticks));
    }

    /// Turns `cell`'s bank into loose soil lying on it until `ticks` of `kind` lie there, or [`TURNED`] is up.
    fn turn_up(&mut self, cell: CellPos, kind: SoilKind, ticks: u32) {
        let mut left = TURNED;
        while left > 0 {
            let lying = self.world.loose_ticks(cell).get(kind.index()).copied().unwrap_or(0);
            let short = u64::from(ticks.saturating_sub(lying));
            // As many units as that takes at the top one's density; a boundary between strata takes another turn.
            let unit = self.world.cut_ticks(cell, 1).and_then(|(_, out)| out.get(kind.index()).copied());
            let units = unit.map_or(0, |n| i64::try_from(short.div_ceil(n.max(1))).unwrap_or(left)).min(left);
            let Some((lower, out)) = self.world.cut_ticks(cell, units) else { return };
            let Ok(bank) = i32::try_from(self.world.solid_units(cell) - lower) else { return };
            self.world.set_bank(cell, bank);
            for (k, n) in SoilKind::ALL.into_iter().zip(out) {
                self.world.deposit_wide(cell, k, n);
            }
            left -= lower;
        }
    }
}
