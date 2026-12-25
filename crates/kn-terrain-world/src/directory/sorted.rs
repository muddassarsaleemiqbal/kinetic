//! Values by key, walked in ascending key order and looked up through a table of the keys' places.

use crate::spread::{least, most};
use rayon::prelude::*;
use serde::ser::{Serialize, SerializeStruct, Serializer};

use super::places::{Key, Places};

/// Values by key. Walking it goes in ascending key order; looking one up, which is most of what is done with it, goes through [`Places`] and
/// takes one look however many there are (`docs/decisions.md` §1272). Saved as one list of `(key, value)` in key order, and what the table
/// looks like reaches nothing outside.
#[derive(Clone, Debug, serde::Deserialize)]
#[serde(from = "Entries<K, V>", bound(deserialize = "K: Key + serde::Deserialize<'de>, V: serde::Deserialize<'de>"))]
pub struct Directory<K, V> {
    /// The keys, in ascending order.
    keys: Vec<K>,
    /// The values, in the order they came in, one put in the place of one taken out, and each one's key.
    values: Vec<V>,
    owners: Vec<K>,
    /// Where each key's value is among them.
    places: Places<K>,
}

/// A directory as it is saved.
#[derive(serde::Deserialize)]
#[serde(rename = "Directory")]
struct Entries<K, V> {
    entries: Vec<(K, V)>,
}

impl<K: Key, V> From<Entries<K, V>> for Directory<K, V> {
    fn from(saved: Entries<K, V>) -> Self {
        let mut out = Self::new();
        for (k, v) in saved.entries {
            let _ = out.get_or_insert_with(k, || v);
        }
        out
    }
}

/// Its entries as they are saved.
struct Saved<'a, K, V>(&'a Directory<K, V>);

impl<K: Key + Serialize, V: Serialize> Serialize for Saved<'_, K, V> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        to.collect_seq(Known { entries: self.0.iter(), left: self.0.len() })
    }
}

/// Entries whose count is known before they are walked, for a save writes it first.
struct Known<I> {
    entries: I,
    left: usize,
}

impl<I: Iterator> Iterator for Known<I> {
    type Item = I::Item;

    fn next(&mut self) -> Option<I::Item> {
        self.left = self.left.saturating_sub(1);
        self.entries.next()
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.left, Some(self.left))
    }
}

impl<K: Key + Serialize, V: Serialize> Serialize for Directory<K, V> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let mut out = to.serialize_struct("Directory", 1)?;
        out.serialize_field("entries", &Saved(self))?;
        out.end()
    }
}

impl<K: Key, V: PartialEq> PartialEq for Directory<K, V> {
    fn eq(&self, other: &Self) -> bool {
        self.keys == other.keys && self.iter().zip(other.iter()).all(|((_, a), (_, b))| a == b)
    }
}

impl<K: Key, V: Eq> Eq for Directory<K, V> {}

impl<K, V> Default for Directory<K, V> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K, V> Directory<K, V> {
    /// An empty directory.
    #[must_use]
    pub const fn new() -> Self {
        Self { keys: Vec::new(), values: Vec::new(), owners: Vec::new(), places: Places::new() }
    }
}

impl<K: Key, V> Directory<K, V> {
    /// How many entries it holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.keys.len()
    }

    /// Whether it holds nothing.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }

    /// The value at `key`.
    #[must_use]
    pub fn get(&self, key: K) -> Option<&V> {
        self.values.get(self.places.get(key)?)
    }

    /// The value at `key`, to change.
    pub fn get_mut(&mut self, key: K) -> Option<&mut V> {
        self.values.get_mut(self.places.get(key)?)
    }

    /// Whether `key` is there.
    #[must_use]
    pub fn contains(&self, key: K) -> bool {
        self.places.get(key).is_some()
    }

    /// The value at `key`, made with `make` first where there is none (always `Some`; an `Option` only because
    /// the list's borrow is checked rather than indexed).
    pub fn get_or_insert_with(&mut self, key: K, make: impl FnOnce() -> V) -> Option<&mut V> {
        let place = match self.places.get(key) {
            Some(place) => place,
            None => {
                let place = self.values.len();
                self.values.push(make());
                self.owners.push(key);
                self.places.set(key, place);
                let at = self.keys.partition_point(|k| *k < key);
                self.keys.insert(at, key);
                place
            }
        };
        self.values.get_mut(place)
    }

    /// Takes the value at `key` out.
    pub fn remove(&mut self, key: K) -> Option<V> {
        let out = self.take(key)?;
        if let Ok(at) = self.keys.binary_search(&key) {
            self.keys.remove(at);
        }
        Some(out)
    }

    /// Takes the value at `key` out, and leaves the key in the list of them.
    fn take(&mut self, key: K) -> Option<V> {
        let place = self.places.remove(key)?;
        self.owners.swap_remove(place);
        let out = self.values.swap_remove(place);
        // The last one has come into its place.
        if let Some(&moved) = self.owners.get(place) {
            self.places.set(moved, place);
        }
        Some(out)
    }

    /// Keeps only the entries `keep` says yes to.
    pub fn retain(&mut self, mut keep: impl FnMut(K, &V) -> bool) {
        let gone: Vec<K> = self.iter().filter(|(k, v)| !keep(*k, v)).map(|(k, _)| k).collect();
        if gone.is_empty() {
            return;
        }
        for &key in &gone {
            let _ = self.take(key);
        }
        self.keys.retain(|k| gone.binary_search(k).is_err());
    }

    /// Every entry, in key order.
    pub fn iter(&self) -> impl Iterator<Item = (K, &V)> {
        self.keys.iter().filter_map(|&k| Some((k, self.get(k)?)))
    }

    /// Every value with its key, in the order they lie in: the same from run to run.
    pub fn into_values(self) -> impl Iterator<Item = (K, V)> {
        self.owners.into_iter().zip(self.values)
    }

    /// Every key, in order.
    pub fn keys(&self) -> impl Iterator<Item = K> + '_ {
        self.keys.iter().copied()
    }
}

impl<K: Key, V> Directory<K, V> {
    /// The values at `wanted`, each to change by itself, in the lists that stand first in them, `lists` in all; none for a key that is not here, and one asked for
    /// twice goes to the first list that asks.
    pub fn lend(&mut self, lists: usize, wanted: impl Iterator<Item = (usize, K)>) -> Vec<Vec<(K, &mut V)>> {
        let mut at: Vec<(usize, usize, K)> =
            wanted.filter_map(|(list, key)| Some((self.places.get(key)?, list, key))).collect();
        at.sort_unstable_by_key(|&(place, list, _)| (place, list));
        at.dedup_by_key(|&mut (place, ..)| place);
        let mut out: Vec<Vec<(K, &mut V)>> = (0..lists).map(|_| Vec::new()).collect();
        let (mut values, mut next) = (self.values.iter_mut(), 0);
        for (place, list, key) in at {
            let Some(value) = values.nth(place - next) else { break };
            next = place + 1;
            if let Some(out) = out.get_mut(list) {
                out.push((key, value));
            }
        }
        out
    }
}

impl<K: Key + Send + Sync, V: Send + Sync> Directory<K, V> {
    /// Every entry, to change, in parallel: each call sees one entry, so the writes are disjoint and the result does
    /// not depend on the number of threads.
    pub fn par_for_each_mut(&mut self, f: impl Fn(K, &mut V) + Send + Sync) {
        self.owners.par_iter().zip(&mut self.values).for_each(|(k, v)| f(*k, v));
    }

    /// The entries at `wanted`, in ascending order and each there once, to change, in parallel, with what `f` returns for each, in their order; none
    /// for a key that is not here. A change takes about `each` µs ([`least`]).
    pub fn par_pick_mut<R: Send>(
        &mut self,
        wanted: &[K],
        each: usize,
        f: impl Fn(K, &mut V) -> R + Send + Sync,
    ) -> Vec<Option<R>> {
        let mut at: Vec<(usize, usize, K)> =
            wanted.iter().enumerate().filter_map(|(n, &key)| Some((self.places.get(key)?, n, key))).collect();
        at.sort_unstable_by_key(|&(place, ..)| place);
        at.dedup_by_key(|&mut (place, ..)| place);
        let (mut values, mut next) = (self.values.iter_mut(), 0);
        let picked: Vec<(usize, K, &mut V)> = at
            .into_iter()
            .filter_map(|(place, n, key)| {
                let value = values.nth(place - next)?;
                next = place + 1;
                Some((n, key, value))
            })
            .collect();
        let least = least(picked.len(), each);
        let most = most(picked.len(), least);
        let did: Vec<(usize, R)> = picked
            .into_par_iter()
            .with_min_len(least)
            .with_max_len(most)
            .map(|(n, key, value)| (n, f(key, value)))
            .collect();
        let mut out: Vec<Option<R>> = wanted.iter().map(|_| None).collect();
        for (n, r) in did {
            if let Some(slot) = out.get_mut(n) {
                *slot = Some(r);
            }
        }
        out
    }

    /// Every entry, to change, in parallel, with what `f` returns for each, in key order.
    pub fn par_map_mut<R: Send>(&mut self, f: impl Fn(K, &mut V) -> R + Send + Sync) -> Vec<R> {
        let mut out: Vec<Option<R>> =
            self.owners.par_iter().zip(&mut self.values).map(|(k, v)| Some(f(*k, v))).collect();
        self.keys.iter().filter_map(|&k| out.get_mut(self.places.get(k)?)?.take()).collect()
    }
}
