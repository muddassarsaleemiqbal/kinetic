//! Work on pieces of ground that cannot reach one another, side by side.
//!
//! A step's changes to the ground follow one another, for each may meet what the last one left. A hundred vehicles on a field stand apart, though,
//! and none reaches another's ground: what each does there comes out the same whether the others have done theirs yet or not. So each piece gets
//! its own patches and loose soil lent to it, as a small world over the same macro ground, and they are put back when it is done
//! (`docs/decisions.md` §1279).

use rayon::prelude::*;

use super::World;
use super::store::SEAM;
use crate::cave::Stir;
use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PATCH_CELLS, PatchKey};
use crate::loose::LooseBlock;
use crate::patch::FinePatch;
use crate::press::HEAPED;
use crate::save::RegionKey;
use crate::spread::least;

/// How far from the cells it names a change to the ground reaches, cells: soil it pushes out rolls up to [`HEAPED`], and the patches are made as far as the
/// seam round where that comes to lie.
pub const CHANGE_REACH: i64 = HEAPED + SEAM;

/// A rectangle of patches: the first and the last, east and south.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plot {
    west_north: [i64; 2],
    east_south: [i64; 2],
}

impl Plot {
    /// The patches that changes about the cells from `first` to `last`, both of them in it, may reach.
    #[must_use]
    pub fn reached(first: CellPos, last: CellPos) -> Self {
        let patch = |x: i64, z: i64| <[i64; 2]>::from(PatchKey::of(CellPos::new(x, z)).coords());
        Self {
            west_north: patch(first.x - CHANGE_REACH, first.z - CHANGE_REACH),
            east_south: patch(last.x + CHANGE_REACH, last.z + CHANGE_REACH),
        }
    }

    /// Its westmost and its eastmost patch.
    #[must_use]
    pub const fn across(&self) -> [i64; 2] {
        [self.west_north[0], self.east_south[0]]
    }

    /// Whether a patch lies in both.
    #[must_use]
    pub fn meets(&self, other: &Self) -> bool {
        let over = |a: &Self, b: &Self| a.west_north.iter().zip(b.east_south).all(|(&low, high)| low <= high);
        over(self, other) && over(other, self)
    }

    /// Its patches.
    fn patches(self) -> impl Iterator<Item = PatchKey> {
        let ([west, north], [east, south]) = (self.west_north, self.east_south);
        (north..=south).flat_map(move |z| (west..=east).map(move |x| PatchKey::at(x, z)))
    }
}

impl World {
    /// Does each of `pieces`' work, each on the patches of its own plots, and returns what each did, in their order. Every cell a piece's work reads or changes
    /// lies in its plots, and no plot of one piece meets one of another: then the ground is left as if they had been done one after another.
    /// A piece takes about `each` µs. `None`, and nothing done, where some of that ground is put away.
    pub fn apart<W: Send, R: Send>(
        &mut self,
        pieces: &mut Vec<(Vec<Plot>, W)>,
        each: usize,
        work: impl Fn(&mut Self, W) -> R + Sync,
    ) -> Option<Vec<R>> {
        if !self.stowed.is_empty() {
            let away = |key: PatchKey| self.stowed.contains(RegionKey::of_patch(key));
            if pieces.iter().flat_map(|(plots, _)| plots).any(|plot| plot.patches().any(away)) {
                return None;
            }
        }
        let lent: Vec<(Self, W)> =
            core::mem::take(pieces).into_iter().map(|(plots, work)| (self.lend(&plots), work)).collect();
        let least = least(lent.len(), each);
        let done: Vec<(Self, R)> = lent
            .into_par_iter()
            .with_min_len(least)
            .map(|(mut world, one)| {
                let did = work(&mut world, one);
                (world, did)
            })
            .collect();
        let out = done
            .into_iter()
            .map(|(world, did)| {
                self.take_back(world);
                did
            })
            .collect();
        self.active.sort_unstable();
        self.active.dedup();
        Some(out)
    }

    /// The ground of `plots` as a world of its own, over the same macro ground. Until it is taken back an empty patch or block stands here in the
    /// place of each.
    fn lend(&mut self, plots: &[Plot]) -> Self {
        let mut out = Self::over(self.ground.clone());
        for key in plots.iter().flat_map(|plot| plot.patches()) {
            if out.patches.contains(key) {
                continue;
            }
            if let Some(height) = self.under(key)
                && out.tables.last() != Some(&(key, height))
            {
                out.tables.push((key, height));
            }
            // Loose soil lies only on a patch that is made.
            let Some(patch) = self.patches.get_mut(key) else { continue };
            let _ = out.patches.get_or_insert_with(key, || core::mem::take(patch));
            let (x, z) = key.coords();
            let blocks = PATCH_CELLS / BLOCK_CELLS;
            for (dx, dz) in (0..blocks).flat_map(|dz| (0..blocks).map(move |dx| (dx, dz))) {
                let at = BlockKey::at(x * blocks + dx, z * blocks + dz);
                if let Some(block) = self.loose.get_mut(at) {
                    let _ = out.loose.get_or_insert_with(at, || core::mem::replace(block, LooseBlock::hole()));
                }
            }
        }
        out.tables.sort_unstable_by_key(|t| t.0);
        out.tables.dedup_by_key(|t| t.0);
        out
    }

    /// Puts what was lent to `world` back, with what was made there, and what it woke.
    fn take_back(&mut self, mut world: Self) {
        for (key, patch) in world.patches.into_values() {
            put(self.patches.get_or_insert_with(key, FinePatch::default), patch);
        }
        for (key, block) in world.loose.into_values() {
            put(self.loose.get_or_insert_with(key, LooseBlock::hole), block);
        }
        self.active.append(&mut world.active);
        for (key, stir) in world.unstable.into_values() {
            if let Some(all) = self.unstable.get_or_insert_with(key, Stir::default) {
                all.join(&stir);
            }
        }
        // What a cell cannot hold is nothing on any real site, and no ledger of it fills.
        let _ = self.overflow.absorb(&mut world.overflow);
    }
}

/// Puts `value` in its `place`.
fn put<T>(place: Option<&mut T>, value: T) {
    if let Some(place) = place {
        *place = value;
    }
}
