//! The step's contact points, flat: one sorted list of touching pairs, each naming its run of points in one shared
//! list. A map of pairs to vectors allocated twelve thousand small vectors and as many tree nodes every step for a
//! pile of boxes; this is two allocations, kept from step to step, and is built in parallel in pair order.

use super::ContactPoint;

/// One touching pair: its bodies (lower index first) and where its points are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PairEntry {
    pub(crate) a: usize,
    pub(crate) b: usize,
    start: usize,
    len: usize,
}

impl PairEntry {
    /// Its first point's index among all the points.
    pub(crate) fn start(&self) -> usize {
        self.start
    }
}

/// Every touching pair, sorted by `(a, b)`, and their points.
#[derive(Clone, Debug, Default)]
pub(crate) struct ContactSet {
    pairs: Vec<PairEntry>,
    points: Vec<ContactPoint>,
}

impl ContactSet {
    /// Empties the set, keeping its storage.
    pub(crate) fn clear(&mut self) {
        self.pairs.clear();
        self.points.clear();
    }

    /// Adds a pair's points; pairs must come in sorted order.
    pub(crate) fn push(&mut self, a: usize, b: usize, points: &[ContactPoint]) {
        if points.is_empty() {
            return;
        }
        self.pairs.push(PairEntry { a, b, start: self.points.len(), len: points.len() });
        self.points.extend_from_slice(points);
    }

    /// Appends another set whose pairs all sort after this one's.
    pub(crate) fn append(&mut self, other: &Self) {
        let offset = self.points.len();
        self.pairs.extend(other.pairs.iter().map(|p| PairEntry { start: p.start + offset, ..*p }));
        self.points.extend_from_slice(&other.points);
    }

    /// The touching pairs, in order.
    pub(crate) fn pairs(&self) -> &[PairEntry] {
        &self.pairs
    }

    /// Every point, in pair order.
    pub(crate) fn points(&self) -> &[ContactPoint] {
        &self.points
    }

    /// The pairs' bodies, in order.
    pub(crate) fn keys(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.pairs.iter().map(|p| (p.a, p.b))
    }

    /// A pair's points.
    pub(crate) fn points_of(&self, pair: &PairEntry) -> &[ContactPoint] {
        self.points.get(pair.start..pair.start + pair.len).unwrap_or(&[])
    }

    /// Every point, in pair order.
    pub(crate) fn points_mut(&mut self) -> &mut [ContactPoint] {
        &mut self.points
    }

    /// A pair's points, if it touches.
    pub(crate) fn get(&self, a: usize, b: usize) -> Option<&[ContactPoint]> {
        let i = self.pairs.binary_search_by(|p| (p.a, p.b).cmp(&(a, b))).ok()?;
        self.pairs.get(i).map(|p| self.points_of(p))
    }

    /// The number of points.
    pub(crate) fn point_count(&self) -> usize {
        self.points.len()
    }

    /// Keeps only the pairs `keep` accepts.
    pub(crate) fn retain(&mut self, mut keep: impl FnMut(usize, usize) -> bool) {
        let old = core::mem::take(self);
        for p in &old.pairs {
            if keep(p.a, p.b) {
                self.push(p.a, p.b, old.points_of(p));
            }
        }
    }
}
