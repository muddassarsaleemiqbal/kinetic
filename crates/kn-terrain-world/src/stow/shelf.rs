//! Putting a region away and bringing it back.

use kn_terrain_soil::{Ledger, SoilKind};
use rayon::prelude::*;

use super::packed::Packed;
use crate::coord::{CellPos, PatchKey};
use crate::patch::FinePatch;
use crate::save::{RegionKey, SaveError};
use crate::worked::cells;
use crate::world::World;

/// A region put away: its delta as [`World::save_region`] writes it, the soil it held (what its bank had lost, and
/// its loose soil and fill, to the tick), and the caller's count of weather ticks when it was put away, so the ticks it
/// missed can be run on it when it comes back.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stowed {
    bytes: Packed,
    dug: Ledger,
    loose: Ledger,
    since: u64,
}

impl Stowed {
    /// Its compressed bytes.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        self.bytes.bytes()
    }

    /// The weather ticks counted when it was put away.
    #[must_use]
    pub const fn since(&self) -> u64 {
        self.since
    }
}

impl World {
    /// Puts region `region` away, `since` being the caller's count of weather ticks: its patches and blocks become
    /// its delta and are freed. Only a quiet region goes: nothing in it or in its eight neighbours is settling, due a
    /// caving check or in the air, so no pass can reach into it while it is away. True where it went; false where it
    /// was not quiet, held nothing or was already away.
    ///
    /// # Errors
    /// Where its delta cannot be written; the region is then left as it was.
    pub fn stow(&mut self, region: RegionKey, since: u64) -> Result<bool, SaveError> {
        if self.stowed.contains(region) || !self.quiet(region) {
            return Ok(false);
        }
        let Some(raw) = self.region_delta(region)? else { return Ok(false) };
        let (Some(dug), loose) = (self.dug_in(Some(region)), self.moved_in(Some(region))) else {
            return Ok(false);
        };
        self.patches.retain(|k, _| RegionKey::of_patch(k) != region);
        self.loose.retain(|k, _| RegionKey::of_block(k) != region);
        let _ = self.stowed.get_or_insert_with(region, || Stowed { bytes: Packed::new(raw), dug, loose, since });
        Ok(true)
    }

    /// Brings region `region` back as it was put away, and returns the weather ticks counted then; `None` where it
    /// was not away.
    ///
    /// # Errors
    /// Where its delta cannot be read; it then stays away.
    pub fn unstow(&mut self, region: RegionKey) -> Result<Option<u64>, SaveError> {
        let Some(stowed) = self.stowed.get(region) else { return Ok(None) };
        let (bytes, since) = (stowed.bytes.clone(), stowed.since);
        self.load_region(region, bytes.bytes())?;
        let _ = self.stowed.remove(region);
        Ok(Some(since))
    }

    /// Whether region `region` is away.
    #[must_use]
    pub fn is_stowed(&self, region: RegionKey) -> bool {
        self.stowed.contains(region)
    }

    /// The regions away, in order.
    #[must_use]
    pub fn stowed_regions(&self) -> Vec<RegionKey> {
        self.stowed.keys().collect()
    }

    /// The weather ticks counted when region `region` was put away; `None` where it is not away.
    #[must_use]
    pub fn stowed_since(&self, region: RegionKey) -> Option<u64> {
        self.stowed.get(region).map(|s| s.since)
    }

    /// The bytes the regions away take.
    #[must_use]
    pub fn stowed_bytes(&self) -> usize {
        self.stowed.iter().map(|(_, s)| s.bytes().len()).sum()
    }

    /// Takes the regions brought back because a change reached into them while they were away, each with the weather
    /// ticks counted when it was put away. A quiet region is put away only where nothing can reach it, so this is
    /// empty on a working site; the caller runs the ticks each missed.
    pub fn take_strays(&mut self) -> Vec<(RegionKey, u64)> {
        core::mem::take(&mut self.strays)
    }

    /// Brings back, before a change is made in it, a region that is away, and keeps it among the strays.
    pub(crate) fn fetch(&mut self, key: PatchKey) {
        let region = RegionKey::of_patch(key);
        if let Ok(Some(since)) = self.unstow(region) {
            self.strays.push((region, since));
        }
    }

    /// Whether anything in `region` or within a patch of it is settling, due a caving check or in the air.
    #[must_use]
    pub fn stirs(&self, region: RegionKey) -> bool {
        self.active.iter().any(|k| region.touches(k.origin()))
            || self.unstable.iter().any(|k| region.touches(k.origin()))
            || self.parcels.iter().any(|p| region.touches(CellPos::under(p.position[0], p.position[2])))
    }

    /// Whether nothing in `region` or its eight neighbours is settling, due a caving check or in the air.
    fn quiet(&self, region: RegionKey) -> bool {
        let near = |r: RegionKey| (r.x - region.x).abs() <= 1 && (r.z - region.z).abs() <= 1;
        !self.active.iter().any(|&k| near(RegionKey::of_block(k)))
            && !self.unstable.iter().any(|&k| near(RegionKey::of_patch(k)))
            && !self.parcels.iter().any(|p| {
                let [x, _, z] = p.position;
                near(RegionKey::of_patch(PatchKey::of(CellPos::under(x, z))))
            })
    }

    /// The native bank dug out below the macro ground over the made patches in `region` (every region for `None`), by kind,
    /// to the tick; `None` where a count passes an integer.
    pub(crate) fn dug_in(&self, region: Option<RegionKey>) -> Option<Ledger> {
        let patches: Vec<_> =
            self.patches.iter().filter(|(k, _)| region.is_none_or(|r| RegionKey::of_patch(*k) == r)).collect();
        let dug: Vec<Option<Ledger>> = patches.into_par_iter().map(|(key, patch)| self.dug_of(key, patch)).collect();
        let mut sum = Ledger::default();
        for patch in dug {
            if !sum.absorb(&mut patch?) {
                return None;
            }
        }
        Some(sum)
    }

    /// The native bank dug out of the patch `patch` at `key`.
    fn dug_of(&self, key: PatchKey, patch: &FinePatch) -> Option<Ledger> {
        let mut sum = Ledger::default();
        for ((i, (&bank, &original)), cell) in patch.bank.iter().zip(&patch.original).enumerate().zip(cells(key)) {
            let fill: i64 = patch.fill.at(i).iter().map(|l| i64::from(l.units)).sum();
            let depth = i64::from(original) - (i64::from(bank) - fill);
            if depth <= 0 {
                continue;
            }
            let ticks = self.strata(cell)?.ticks(0, depth)?;
            if !SoilKind::ALL.iter().zip(ticks).all(|(&k, n)| sum.add(k, n)) {
                return None;
            }
        }
        Some(sum)
    }

    /// The loose soil and the fill in `region` (every region for `None`), by kind.
    pub(crate) fn moved_in(&self, region: Option<RegionKey>) -> Ledger {
        let mut sum = self.loose_in(region);
        let _ = sum.absorb(&mut self.fill_in(region));
        sum
    }

    /// The loose soil on the ground in `region` (every region for `None`), by kind.
    pub(crate) fn loose_in(&self, region: Option<RegionKey>) -> Ledger {
        let mut sum = Ledger::default();
        for (_, b) in self.loose.iter().filter(|(k, _)| region.is_none_or(|r| RegionKey::of_block(*k) == r)) {
            for i in 0..crate::loose::BLOCK_AREA {
                for (k, n) in SoilKind::ALL.iter().zip(b.cell(i)) {
                    let _ = sum.add(*k, u64::from(n));
                }
            }
        }
        sum
    }

    /// The soil in the regions away: what their banks had lost, and their loose soil and fill.
    pub(crate) fn stowed_soil(&self) -> (Ledger, Ledger) {
        let (mut dug, mut loose) = (Ledger::default(), Ledger::default());
        for (_, s) in self.stowed.iter() {
            let _ = dug.absorb(&mut s.dug.clone());
            let _ = loose.absorb(&mut s.loose.clone());
        }
        (dug, loose)
    }
}
