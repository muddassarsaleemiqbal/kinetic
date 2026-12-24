//! One region's delta.

use std::io::Read;

use rayon::prelude::*;

use crate::coord::{BlockKey, CellPos, PatchKey};
use crate::fill::Fill;
use crate::loose::LooseBlock;
use crate::patch::{Depths, FinePatch, PATCH_AREA};
use crate::save::rle::{decode, encode};
use crate::stow::compress;
use crate::world::World;

/// Patches along a region's side: 256 of 4 m, 1,024 m (`terrain.md` §2.4).
pub const REGION_PATCHES: i64 = 256;

/// Loose blocks along a region's side.
const REGION_BLOCKS: i64 = 2 * REGION_PATCHES;

/// A region, by its coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct RegionKey {
    /// Regions east.
    pub x: i64,
    /// Regions south.
    pub z: i64,
}

/// A save that could not be written or read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SaveError {
    /// The binary form failed.
    Form(kn_save::Error),
    /// The compressed bytes could not be read.
    Compressed,
    /// A patch's cells did not add up to a patch.
    Patch,
}

/// One patch's changes: each array as runs, the bank as its difference from the macro ground.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct PatchDelta {
    local: u16,
    bank: Vec<(u16, i32)>,
    fill: Fill,
    dug: Vec<(u16, i32)>,
    laid: Vec<(u16, i32)>,
    compaction: Vec<(u16, u32)>,
    moisture_frost: Vec<(u16, u16)>,
    depths: Vec<(u16, Depths)>,
    snow_mm: Vec<(u16, u16)>,
    snow_density: Vec<(u16, u8)>,
    snow_glaze: Vec<(u16, u8)>,
    puddle_nm: Vec<(u16, u32)>,
    strata: Vec<(u16, u16)>,
    soaked_mm: Vec<(u16, u16)>,
}

/// What a region holds that the macro ground does not.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct RegionDelta {
    /// Changed patches.
    patches: Vec<PatchDelta>,
    /// Patches made but unchanged (made by the seam rule), so a reload makes them too.
    made: Vec<u16>,
    /// Loose blocks, by their place in the region.
    blocks: Vec<(u32, LooseBlock)>,
}

impl PatchDelta {
    /// What `patch` at `key` holds that it had not as it was `made`; none where nothing has changed.
    fn of(key: PatchKey, patch: &FinePatch, made: &FinePatch) -> Option<Self> {
        let bank = || patch.bank.iter().zip(&patch.original).map(|(b, o)| b.wrapping_sub(*o)).collect::<Vec<_>>();
        (!patch.untouched(made)).then(|| Self {
            local: local_patch(key),
            bank: encode(&bank()),
            fill: patch.fill.clone(),
            dug: patch.dug.clone(),
            laid: patch.laid.clone(),
            compaction: encode(&patch.compaction),
            moisture_frost: encode(&patch.moisture_frost),
            depths: encode(&patch.depths),
            snow_mm: encode(&patch.snow_mm),
            snow_density: encode(&patch.snow_density),
            snow_glaze: encode(&patch.snow_glaze),
            puddle_nm: encode(&patch.puddle_nm),
            strata: encode(&patch.strata),
            soaked_mm: encode(&patch.soaked_mm),
        })
    }
}

impl RegionKey {
    /// The region holding patch `key`.
    #[must_use]
    pub fn of_patch(key: PatchKey) -> Self {
        let (px, pz) = key.coords();
        Self { x: px.div_euclid(REGION_PATCHES), z: pz.div_euclid(REGION_PATCHES) }
    }

    /// The region holding block `key`.
    #[must_use]
    pub fn of_block(key: BlockKey) -> Self {
        let (bx, bz) = key.coords();
        Self { x: bx.div_euclid(REGION_BLOCKS), z: bz.div_euclid(REGION_BLOCKS) }
    }

    /// Whether `cell` lies in it or within a patch of its edge.
    #[must_use]
    pub fn touches(self, cell: CellPos) -> bool {
        let (px, pz) = PatchKey::of(cell).coords();
        let by = |at: i64, region: i64| (-1..=REGION_PATCHES).contains(&(at - region * REGION_PATCHES));
        by(px, self.x) && by(pz, self.z)
    }
}

impl World {
    /// Region `region`'s delta, compressed: empty where nothing in it has been made.
    ///
    /// # Errors
    /// Where the binary form fails.
    pub fn save_region(&self, region: RegionKey) -> Result<Vec<u8>, SaveError> {
        Ok(self.region_delta(region)?.map_or_else(Vec::new, |raw| compress(&raw)))
    }

    /// Region `region`'s delta before it is compressed; none where nothing in it has been made.
    pub(crate) fn region_delta(&self, region: RegionKey) -> Result<Option<Vec<u8>>, SaveError> {
        let mut delta = RegionDelta::default();
        let patches: Vec<_> = self.patches.iter().filter(|(k, _)| RegionKey::of_patch(*k) == region).collect();
        let deltas: Vec<_> = patches
            .into_par_iter()
            .map(|(key, patch)| {
                (local_patch(key), PatchDelta::of(key, patch, &FinePatch::from_macro(key, &self.ground)))
            })
            .collect();
        for (local, changed) in deltas {
            match changed {
                Some(patch) => delta.patches.push(patch),
                None => delta.made.push(local),
            }
        }
        for (key, block) in self.loose.iter().filter(|(k, _)| RegionKey::of_block(*k) == region) {
            delta.blocks.push((local_block(key), block.clone()));
        }
        if delta == RegionDelta::default() {
            return Ok(None);
        }
        kn_save::to_bytes(&delta).map(Some).map_err(SaveError::Form)
    }

    /// Replaces region `region` with the delta `bytes` (empty for an untouched region).
    ///
    /// # Errors
    /// Where the bytes are not a region delta; the region is then left as it was.
    pub fn load_region(&mut self, region: RegionKey, bytes: &[u8]) -> Result<(), SaveError> {
        let delta = if bytes.is_empty() {
            RegionDelta::default()
        } else {
            let mut raw = Vec::new();
            let mut source = bytes;
            ruzstd::decoding::StreamingDecoder::new(&mut source)
                .map_err(|_| SaveError::Compressed)?
                .read_to_end(&mut raw)
                .map_err(|_| SaveError::Compressed)?;
            kn_save::from_bytes::<RegionDelta>(&raw).map_err(SaveError::Form)?
        };
        let mut patches = Vec::new();
        for d in delta.patches {
            let key = patch_at(region, d.local);
            let mut p = FinePatch::from_macro(key, &self.ground);
            let diffs: Vec<i32> = decode(&d.bank, PATCH_AREA).ok_or(SaveError::Patch)?;
            p.bank = p.original.iter().zip(diffs).map(|(o, d)| o.wrapping_add(d)).collect();
            p.fill = d.fill;
            p.dug = d.dug;
            p.laid = d.laid;
            p.compaction = decode(&d.compaction, PATCH_AREA).ok_or(SaveError::Patch)?;
            p.moisture_frost = decode(&d.moisture_frost, PATCH_AREA).ok_or(SaveError::Patch)?;
            if !d.snow_glaze.is_empty() {
                p.snow_glaze = decode(&d.snow_glaze, PATCH_AREA).ok_or(SaveError::Patch)?;
            }
            if !d.depths.is_empty() {
                p.depths = decode(&d.depths, PATCH_AREA).ok_or(SaveError::Patch)?;
            }
            p.snow_mm = decode(&d.snow_mm, PATCH_AREA).ok_or(SaveError::Patch)?;
            p.snow_density = decode(&d.snow_density, PATCH_AREA).ok_or(SaveError::Patch)?;
            p.puddle_nm = decode(&d.puddle_nm, PATCH_AREA).ok_or(SaveError::Patch)?;
            p.strata = decode(&d.strata, PATCH_AREA).ok_or(SaveError::Patch)?;
            if !d.soaked_mm.is_empty() {
                p.soaked_mm = decode(&d.soaked_mm, PATCH_AREA).ok_or(SaveError::Patch)?;
            }
            patches.push((key, p));
        }
        self.patches.retain(|k, _| RegionKey::of_patch(k) != region);
        self.loose.retain(|k, _| RegionKey::of_block(k) != region);
        for (key, p) in patches {
            let _ = self.patches.get_or_insert_with(key, || p);
        }
        for &local in &delta.made {
            let key = patch_at(region, local);
            let ground = &self.ground;
            let _ = self.patches.get_or_insert_with(key, || FinePatch::from_macro(key, ground));
        }
        for (local, block) in delta.blocks {
            let _ = self.loose.get_or_insert_with(block_at(region, local), || block);
        }
        Ok(())
    }

    /// Every region holding a patch or a block, in order.
    #[must_use]
    pub fn regions(&self) -> Vec<RegionKey> {
        let mut out: Vec<RegionKey> = Vec::new();
        // Keys that follow one another lie mostly in one region.
        for region in self.patches.keys().map(RegionKey::of_patch).chain(self.loose.keys().map(RegionKey::of_block)) {
            if out.last() != Some(&region) {
                out.push(region);
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// A patch's place in its region, row by row.
fn local_patch(key: PatchKey) -> u16 {
    let (px, pz) = key.coords();
    u16::try_from(pz.rem_euclid(REGION_PATCHES) * REGION_PATCHES + px.rem_euclid(REGION_PATCHES)).unwrap_or(0)
}

/// The patch at place `local` in `region`.
fn patch_at(region: RegionKey, local: u16) -> PatchKey {
    let l = i64::from(local);
    PatchKey::at(region.x * REGION_PATCHES + l % REGION_PATCHES, region.z * REGION_PATCHES + l / REGION_PATCHES)
}

/// A block's place in its region, row by row.
fn local_block(key: BlockKey) -> u32 {
    let (bx, bz) = key.coords();
    u32::try_from(bz.rem_euclid(REGION_BLOCKS) * REGION_BLOCKS + bx.rem_euclid(REGION_BLOCKS)).unwrap_or(0)
}

/// The block at place `local` in `region`.
fn block_at(region: RegionKey, local: u32) -> BlockKey {
    let l = i64::from(local);
    BlockKey::at(region.x * REGION_BLOCKS + l % REGION_BLOCKS, region.z * REGION_BLOCKS + l / REGION_BLOCKS)
}
