//! A flat list of `(key, value)` in ascending key order, looked up by binary search.

use rayon::prelude::*;
use serde::ser::{Serialize, SerializeStruct, Serializer};

/// Values by key, in ascending key order: the keys in a list of their own, close together, for looking one up is most of what is done with it
/// (`docs/decisions.md` §1271). Saved as one list of `(key, value)`.
#[derive(Clone, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(from = "Entries<K, V>")]
pub struct Directory<K, V> {
    keys: Vec<K>,
    values: Vec<V>,
}

/// A directory as it is saved.
#[derive(serde::Deserialize)]
#[serde(rename = "Directory")]
struct Entries<K, V> {
    entries: Vec<(K, V)>,
}

impl<K, V> From<Entries<K, V>> for Directory<K, V> {
    fn from(saved: Entries<K, V>) -> Self {
        let (keys, values) = saved.entries.into_iter().unzip();
        Self { keys, values }
    }
}

/// Its entries as they are saved.
struct Saved<'a, K, V>(&'a Directory<K, V>);

impl<K: Serialize, V: Serialize> Serialize for Saved<'_, K, V> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        to.collect_seq(self.0.keys.iter().zip(&self.0.values))
    }
}

impl<K: Serialize, V: Serialize> Serialize for Directory<K, V> {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        let mut out = to.serialize_struct("Directory", 1)?;
        out.serialize_field("entries", &Saved(self))?;
        out.end()
    }
}

impl<K, V> Default for Directory<K, V> {
    fn default() -> Self {
        Self::new()
    }
}

impl<K, V> Directory<K, V> {
    /// An empty directory.
    #[must_use]
    pub const fn new() -> Self {
        Self { keys: Vec::new(), values: Vec::new() }
    }
}

impl<K: Ord + Copy, V> Directory<K, V> {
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
        self.find(key).ok().and_then(|i| self.values.get(i))
    }

    /// The value at `key`, to change.
    pub fn get_mut(&mut self, key: K) -> Option<&mut V> {
        self.find(key).ok().and_then(|i| self.values.get_mut(i))
    }

    /// Whether `key` is there.
    #[must_use]
    pub fn contains(&self, key: K) -> bool {
        self.find(key).is_ok()
    }

    /// The value at `key`, made with `make` first where there is none (always `Some`; an `Option` only because
    /// the list's borrow is checked rather than indexed).
    pub fn get_or_insert_with(&mut self, key: K, make: impl FnOnce() -> V) -> Option<&mut V> {
        let i = match self.find(key) {
            Ok(i) => i,
            Err(i) => {
                self.keys.insert(i, key);
                self.values.insert(i, make());
                i
            }
        };
        self.values.get_mut(i)
    }

    /// Takes the value at `key` out.
    pub fn remove(&mut self, key: K) -> Option<V> {
        self.find(key).ok().map(|i| {
            self.keys.remove(i);
            self.values.remove(i)
        })
    }

    /// Keeps only the entries `keep` says yes to.
    pub fn retain(&mut self, mut keep: impl FnMut(K, &V) -> bool) {
        let kept: Vec<bool> = self.iter().map(|(k, v)| keep(k, v)).collect();
        let (mut of_keys, mut of_values) = (kept.iter(), kept.iter());
        self.keys.retain(|_| of_keys.next().copied().unwrap_or(true));
        self.values.retain(|_| of_values.next().copied().unwrap_or(true));
    }

    /// Every entry, in key order.
    pub fn iter(&self) -> impl Iterator<Item = (K, &V)> {
        self.keys.iter().copied().zip(&self.values)
    }

    /// Every key, in order.
    pub fn keys(&self) -> impl Iterator<Item = K> + '_ {
        self.keys.iter().copied()
    }

    /// Every entry, to change, in key order.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (K, &mut V)> {
        self.keys.iter().copied().zip(&mut self.values)
    }

    /// Where `key` is, or where it would go.
    fn find(&self, key: K) -> Result<usize, usize> {
        self.keys.binary_search(&key)
    }
}

impl<K: Ord + Copy + Send + Sync, V: Send + Sync> Directory<K, V> {
    /// Every entry, to change, in parallel: each call sees one entry, so the writes are disjoint and the result does
    /// not depend on the number of threads.
    pub fn par_for_each_mut(&mut self, f: impl Fn(K, &mut V) + Send + Sync) {
        self.keys.par_iter().zip(&mut self.values).for_each(|(k, v)| f(*k, v));
    }

    /// Every entry, to change, in parallel, with what `f` returns for each, in key order.
    pub fn par_map_mut<R: Send>(&mut self, f: impl Fn(K, &mut V) -> R + Send + Sync) -> Vec<R> {
        self.keys.par_iter().zip(&mut self.values).map(|(k, v)| f(*k, v)).collect()
    }
}
