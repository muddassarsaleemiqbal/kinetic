//! Where each key's value is in a list: a table that one look answers.
//!
//! Open addressing with linear probing, at most half full (Knuth, *The Art of Computer Programming*, vol. 3, 2nd ed., 1998, §6.4, Algorithm L), a key taken out by
//! moving those behind it back (Algorithm R), so no mark is left where it was. A key's first look is by the high bits of its product with 2⁶⁴ over the golden
//! ratio (Fibonacci hashing, ibid.). The order of the table is never walked, so it reaches nothing.

use crate::coord::{BlockKey, PatchKey, TileKey};
use crate::save::RegionKey;

/// A key of a [`super::Directory`].
pub trait Key: Ord + Copy {
    /// All of it in 64 bits: two keys with the same have the same first look, and no more than that.
    fn bits(self) -> u64;
}

impl Key for u64 {
    fn bits(self) -> u64 {
        self
    }
}

impl Key for PatchKey {
    fn bits(self) -> u64 {
        self.0
    }
}

impl Key for BlockKey {
    fn bits(self) -> u64 {
        self.0
    }
}

impl Key for TileKey {
    fn bits(self) -> u64 {
        self.0
    }
}

impl Key for RegionKey {
    fn bits(self) -> u64 {
        self.x.cast_unsigned().rotate_left(32) ^ self.z.cast_unsigned()
    }
}

/// 2⁶⁴ over the golden ratio, odd.
const GOLDEN: u64 = 0x9E37_79B9_7F4A_7C15;

/// A place in the table: a key and where its value is; none where no key is.
type Slot<K> = Option<(K, u32)>;

/// The table.
#[derive(Clone, Debug)]
pub struct Places<K> {
    /// A power of two of slots, at most half of them taken; none before the first key.
    slots: Vec<Slot<K>>,
    /// How many keys there are.
    held: usize,
}

impl<K> Places<K> {
    /// No keys.
    pub const fn new() -> Self {
        Self { slots: Vec::new(), held: 0 }
    }
}

impl<K: Key> Places<K> {
    /// Where the value of `key` is.
    pub fn get(&self, key: K) -> Option<usize> {
        let mut at = self.first(key)?;
        loop {
            let (k, place) = (*self.slots.get(at)?)?;
            if k == key {
                return usize::try_from(place).ok();
            }
            at = self.next(at);
        }
    }

    /// Has the value of `key` at `place`, where it was before or a new key.
    pub fn set(&mut self, key: K, place: usize) {
        let Ok(place) = u32::try_from(place) else { return };
        if 2 * (self.held + 1) > self.slots.len() {
            self.grow();
        }
        if self.put(key, place) {
            self.held += 1;
        }
    }

    /// Takes `key` out: where its value was.
    pub fn remove(&mut self, key: K) -> Option<usize> {
        let mut at = self.first(key)?;
        let place = loop {
            let (k, place) = (*self.slots.get(at)?)?;
            if k == key {
                break place;
            }
            at = self.next(at);
        };
        self.held -= 1;
        // Those behind it that were looked for past here come back, so that a look that stops at an empty slot has missed none.
        let mut empty = at;
        loop {
            at = self.next(at);
            let Some(&Some((k, _))) = self.slots.get(at) else { break };
            let first = self.first(k)?;
            let stays = if empty <= at { empty < first && first <= at } else { empty < first || first <= at };
            if !stays {
                self.slots.swap(empty, at);
                empty = at;
            }
        }
        if let Some(slot) = self.slots.get_mut(empty) {
            *slot = None;
        }
        usize::try_from(place).ok()
    }

    /// Puts `key` in the table with `place`; whether it is new there.
    fn put(&mut self, key: K, place: u32) -> bool {
        let Some(mut at) = self.first(key) else { return false };
        loop {
            let next = self.next(at);
            let Some(slot) = self.slots.get_mut(at) else { return false };
            let new = slot.is_none();
            if new || slot.is_some_and(|(k, _)| k == key) {
                *slot = Some((key, place));
                return new;
            }
            at = next;
        }
    }

    /// Twice as many slots.
    fn grow(&mut self) {
        let wide = (2 * self.slots.len()).max(16);
        let was = core::mem::replace(&mut self.slots, vec![None; wide]);
        for (key, place) in was.into_iter().flatten() {
            self.put(key, place);
        }
    }

    /// Where a look for `key` starts; none in a table of no slots.
    fn first(&self, key: K) -> Option<usize> {
        let bits = self.slots.len().checked_ilog2()?;
        usize::try_from(key.bits().wrapping_mul(GOLDEN) >> (64 - bits)).ok()
    }

    /// The slot after `at`, round the end.
    const fn next(&self, at: usize) -> usize {
        (at + 1) & (self.slots.len().wrapping_sub(1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Twenty thousand keys come and go by a fixed sequence, close together and far apart, and after each the table and a sorted list agree on it and on
    /// one beside it; at the end on all.
    #[test]
    fn a_table_of_places_agrees_with_a_sorted_list() {
        let mut table = Places::new();
        let mut list: Vec<(u64, usize)> = Vec::new();
        let mut x = 1u64;
        for n in 0..20_000usize {
            x = x.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            let key = if x >> 63 == 0 { (x >> 33) % 700 } else { ((x >> 33) % 700) << 40 };
            match list.binary_search_by_key(&key, |e| e.0) {
                Ok(at) if x & 0x1000 == 0 => assert_eq!(table.remove(key), Some(list.remove(at).1)),
                Ok(at) => {
                    list[at].1 = n;
                    table.set(key, n);
                }
                Err(at) => {
                    assert_eq!(table.remove(key), None);
                    list.insert(at, (key, n));
                    table.set(key, n);
                }
            }
            for k in [key, key + 1] {
                assert_eq!(table.get(k), list.binary_search_by_key(&k, |e| e.0).ok().map(|at| list[at].1), "{k}");
            }
        }
        assert!(list.len() > 500, "{} keys left", list.len());
        assert!(list.iter().all(|&(k, place)| table.get(k) == Some(place)));
        assert_eq!(table.held, list.len());
    }
}
