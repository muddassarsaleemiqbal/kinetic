//! A flat list of `(key, value)` in ascending key order, looked up by binary search.

use rayon::prelude::*;

/// Values by key, in ascending key order.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Directory<K, V> {
    entries: Vec<(K, V)>,
}

impl<K, V> Default for Directory<K, V> {
    fn default() -> Self {
        Self { entries: Vec::new() }
    }
}

impl<K: Ord + Copy, V> Directory<K, V> {
    /// An empty directory.
    #[must_use]
    pub const fn new() -> Self {
        Self { entries: Vec::new() }
    }

    /// How many entries it holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether it holds nothing.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The value at `key`.
    #[must_use]
    pub fn get(&self, key: K) -> Option<&V> {
        self.find(key).ok().and_then(|i| self.entries.get(i)).map(|(_, v)| v)
    }

    /// The value at `key`, to change.
    pub fn get_mut(&mut self, key: K) -> Option<&mut V> {
        self.find(key).ok().and_then(|i| self.entries.get_mut(i)).map(|(_, v)| v)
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
                self.entries.insert(i, (key, make()));
                i
            }
        };
        self.entries.get_mut(i).map(|(_, v)| v)
    }

    /// Takes the value at `key` out.
    pub fn remove(&mut self, key: K) -> Option<V> {
        self.find(key).ok().map(|i| self.entries.remove(i).1)
    }

    /// Keeps only the entries `keep` says yes to.
    pub fn retain(&mut self, mut keep: impl FnMut(K, &V) -> bool) {
        self.entries.retain(|(k, v)| keep(*k, v));
    }

    /// Every entry, in key order.
    pub fn iter(&self) -> impl Iterator<Item = (K, &V)> {
        self.entries.iter().map(|(k, v)| (*k, v))
    }

    /// Every key, in order.
    pub fn keys(&self) -> impl Iterator<Item = K> + '_ {
        self.entries.iter().map(|(k, _)| *k)
    }

    /// Every entry, to change, in key order.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (K, &mut V)> {
        self.entries.iter_mut().map(|(k, v)| (*k, v))
    }

    /// Where `key` is, or where it would go.
    fn find(&self, key: K) -> Result<usize, usize> {
        self.entries.binary_search_by(|(k, _)| k.cmp(&key))
    }
}

impl<K: Ord + Copy + Send + Sync, V: Send + Sync> Directory<K, V> {
    /// Every entry, to change, in parallel: each call sees one entry, so the writes are disjoint and the result does
    /// not depend on the number of threads.
    pub fn par_for_each_mut(&mut self, f: impl Fn(K, &mut V) + Send + Sync) {
        self.entries.par_iter_mut().for_each(|(k, v)| f(*k, v));
    }

    /// Every entry, to change, in parallel, with what `f` returns for each, in key order.
    pub fn par_map_mut<R: Send>(&mut self, f: impl Fn(K, &mut V) -> R + Send + Sync) -> Vec<R> {
        self.entries.par_iter_mut().map(|(k, v)| f(*k, v)).collect()
    }
}
