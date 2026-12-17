//! The terrain state and its plain reads and writes.

use kn_terrain_soil::{Ledger, SoilKind};

use crate::coord::{BlockKey, CellPos, PatchKey};
use crate::directory::Directory;
use crate::loose::LooseBlock;
use crate::macro_tile::MacroMap;
use crate::patch::FinePatch;

/// How far around a change the neighbouring patches are made: 0.5 m, four cells, so a patch's edge never meets
/// unmade ground mid-change and the surface never cracks (`terrain.md` §2.5, seam-free stitching).
const SEAM: i64 = 4;

/// The terrain.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct World {
    pub(crate) ground: MacroMap,
    pub(crate) patches: Directory<PatchKey, FinePatch>,
    pub(crate) loose: Directory<BlockKey, LooseBlock>,
    /// The blocks to relax on the next pass, in key order.
    pub(crate) active: Vec<BlockKey>,
    /// Ticks a cell could not hold (a cell holds 2,684 kg of one kind at most, 89.5 m of loose gravel on one
    /// column): kept here so the total never changes; zero on any real site.
    pub(crate) overflow: Ledger,
}

impl World {
    /// Terrain over `ground`, untouched.
    #[must_use]
    pub fn new(ground: MacroMap) -> Self {
        Self { ground, patches: Directory::new(), loose: Directory::new(), active: Vec::new(), overflow: Ledger::new() }
    }

    /// The macro ground.
    #[must_use]
    pub const fn ground(&self) -> &MacroMap {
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

    /// The solid ground's height at `cell`, in 40 µm units: the patch's bank where one is made, the macro ground
    /// otherwise (the two agree until the ground is changed).
    #[must_use]
    pub fn solid_units(&self, cell: CellPos) -> i64 {
        self.patches
            .get(PatchKey::of(cell))
            .and_then(|p| p.bank(cell))
            .map_or_else(|| self.ground.height_units(cell), i64::from)
    }

    /// The loose soil at `cell`, in ticks per kind.
    #[must_use]
    pub fn loose_ticks(&self, cell: CellPos) -> [u32; 8] {
        self.loose.get(BlockKey::of(cell)).map_or([0; 8], |b| b.cell(cell.in_block()))
    }

    /// All the loose soil, with any that could not be stored.
    #[must_use]
    pub fn total(&self) -> Ledger {
        let mut sum = self.overflow;
        for (_, b) in self.loose.iter() {
            for i in 0..crate::loose::BLOCK_AREA {
                for (k, n) in SoilKind::ALL.iter().zip(b.cell(i)) {
                    let _ = sum.add(*k, u64::from(n));
                }
            }
        }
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
        self.wake(key);
        true
    }

    /// Makes the fine patches within the seam distance of `cell`.
    pub(crate) fn make_near(&mut self, cell: CellPos) {
        for dz in [-SEAM, 0, SEAM] {
            for dx in [-SEAM, 0, SEAM] {
                let key = PatchKey::of(CellPos::new(cell.x + dx, cell.z + dz));
                let ground = &self.ground;
                let _ = self.patches.get_or_insert_with(key, || FinePatch::from_macro(key, ground));
            }
        }
    }

    /// Wakes `key` and its eight neighbours for the next pass.
    pub(crate) fn wake(&mut self, key: BlockKey) {
        for dz in -1..=1 {
            for dx in -1..=1 {
                let k = key.offset(dx, dz);
                if self.loose.contains(k)
                    && let Err(at) = self.active.binary_search(&k)
                {
                    self.active.insert(at, k);
                }
            }
        }
    }
}
