//! Work on pieces of ground that cannot reach one another, side by side.
//!
//! A step's changes to the ground follow one another, for each may meet what the last one left. A hundred vehicles on a field stand apart, though,
//! and none reaches another's ground: what each does there comes out the same whether the others have done theirs yet or not. So each piece gets
//! its own patches and loose soil lent to it, as a small world over the same macro ground, and they are put back when it is done
//! (`docs/decisions.md` §1279).

use kn_units::Meters;
use rayon::prelude::*;

use super::World;
use super::store::SEAM;
use crate::cave::Stir;
use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PATCH_CELLS, PatchKey};
use crate::directory::{Directory, Key};
use crate::loose::LooseBlock;
use crate::patch::FinePatch;
use crate::press::HEAPED;
use crate::save::RegionKey;
use crate::spread::{least, most};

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
    pub fn patches(self) -> impl Iterator<Item = PatchKey> {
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
        let (plots, works): (Vec<Vec<Plot>>, Vec<W>) = core::mem::take(pieces).into_iter().unzip();
        let count = plots.len();
        let wanted = || plots.iter().enumerate().flat_map(|(n, all)| all.iter().map(move |plot| (n, plot)));
        let keys = || wanted().flat_map(|(n, plot)| plot.patches().map(move |key| (n, key)));
        let tables = &self.tables;
        let heights = |plots: &[Plot]| {
            let mut out: Vec<(PatchKey, Meters)> = Vec::new();
            if !tables.is_empty() {
                let at = |key: PatchKey| tables.binary_search_by_key(&key, |t| t.0).ok().and_then(|n| tables.get(n));
                out.extend(plots.iter().flat_map(|plot| plot.patches()).filter_map(at));
                out.sort_unstable_by_key(|t| t.0);
                out.dedup_by_key(|t| t.0);
            }
            out
        };
        let patches = self.patches.lend(count, keys());
        // Loose soil lies only on a patch that is made.
        let made: Vec<(usize, PatchKey)> =
            patches.iter().enumerate().flat_map(|(n, all)| all.iter().map(move |&(key, _)| (n, key))).collect();
        let blocks = made.into_iter().flat_map(|(n, key)| blocks_of(key).map(move |at| (n, at)));
        let loose = self.loose.lend(count, blocks);
        let ground = &self.ground;
        let lent: Vec<_> = plots.iter().zip(works).zip(patches.into_iter().zip(loose)).collect();
        let least = least(lent.len(), each);
        let most = most(lent.len(), least);
        let done: Vec<(Self, R)> = lent
            .into_par_iter()
            .with_min_len(least)
            .with_max_len(most)
            .map(|((plots, one), (mut patches, mut loose))| {
                let mut world = Self::over(ground.clone());
                world.tables = heights(plots);
                fetch(&mut world.patches, &mut patches, FinePatch::default);
                fetch(&mut world.loose, &mut loose, LooseBlock::hole);
                let did = work(&mut world, one);
                world.patches = put_back(core::mem::take(&mut world.patches), patches);
                world.loose = put_back(core::mem::take(&mut world.loose), loose);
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
        self.weather_stirred.sort_unstable();
        self.weather_stirred.dedup();
        Some(out)
    }

    /// Takes over what `world`, a piece of this ground, made and woke there.
    fn take_back(&mut self, mut world: Self) {
        for (key, patch) in world.patches.into_values() {
            put(self.patches.get_or_insert_with(key, FinePatch::default), patch);
        }
        for (key, block) in world.loose.into_values() {
            put(self.loose.get_or_insert_with(key, LooseBlock::hole), block);
        }
        self.active.append(&mut world.active);
        self.weather_stirred.append(&mut world.weather_stirred);
        for (key, stir) in world.unstable.into_values() {
            if let Some(all) = self.unstable.get_or_insert_with(key, Stir::default) {
                all.join(&stir);
            }
        }
        // What a cell cannot hold is nothing on any real site, and no ledger of it fills.
        let _ = self.overflow.absorb(&mut world.overflow);
    }
}

/// The blocks of loose soil on the patch `key`.
fn blocks_of(key: PatchKey) -> impl Iterator<Item = BlockKey> {
    let ((x, z), across) = (key.coords(), PATCH_CELLS / BLOCK_CELLS);
    (0..across).flat_map(move |dz| (0..across).map(move |dx| BlockKey::at(x * across + dx, z * across + dz)))
}

/// Moves what is `lent` into `own`, an `empty` one left in the place of each.
fn fetch<K: Key, V>(own: &mut Directory<K, V>, lent: &mut [(K, &mut V)], empty: impl Fn() -> V) {
    for (key, value) in lent {
        let _ = own.get_or_insert_with(*key, || core::mem::replace(*value, empty()));
    }
}

/// Moves what was lent back from `own` to where it came from, and gives back what was made there.
fn put_back<K: Key, V>(own: Directory<K, V>, lent: Vec<(K, &mut V)>) -> Directory<K, V> {
    let (mut lent, mut made) = (lent.into_iter().peekable(), Directory::new());
    for (key, value) in own.into_values() {
        // They lie in the order they came in, what was made after them behind.
        match lent.next_if(|(k, _)| *k == key) {
            Some((_, place)) => *place = value,
            None => {
                let _ = made.get_or_insert_with(key, || value);
            }
        }
    }
    made
}

/// Puts `value` in its `place`.
fn put<T>(place: Option<&mut T>, value: T) {
    if let Some(place) = place {
        *place = value;
    }
}
