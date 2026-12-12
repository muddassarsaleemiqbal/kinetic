//! The step's contact points, flat: one sorted list of touching pairs, each naming its run of points in one shared
//! list. A map of pairs to vectors allocated twelve thousand small vectors and as many tree nodes every step for a
//! pile of boxes; this is two allocations, kept from step to step, and is built in parallel in pair order.

use rayon::prelude::*;

use crate::ContactPoint;

/// One touching pair: its bodies (lower index first), where its points are, and how its manifold was found.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PairEntry {
    /// The lower body.
    pub a: usize,
    /// The higher body.
    pub b: usize,
    start: usize,
    len: usize,
    /// When the manifold was found: b's pose in a's coordinates, and the distance out to which points were taken.
    pub found: Found,
}

/// How a pair's manifold was found: b's pose in a's coordinates then, and the distance out to which its points
/// were taken.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Found {
    /// b's pose in a's coordinates.
    pub relative: kn_body::Pose,
    /// The distance out to which the points were taken.
    pub reach: f64,
}

impl PairEntry {
    /// Its first point's index among all the points.
    #[inline]
    pub fn start(&self) -> usize {
        self.start
    }
}

/// Every touching pair, sorted by `(a, b)`, and their points.
#[derive(Clone, Debug, Default)]
pub struct ContactSet {
    pairs: Vec<PairEntry>,
    points: Vec<ContactPoint>,
}

impl ContactSet {
    /// Adds a pair's points; pairs must come in sorted order.
    #[inline]
    pub fn push(&mut self, a: usize, b: usize, points: &[ContactPoint], found: Found) {
        if points.is_empty() {
            return;
        }
        self.pairs.push(PairEntry { a, b, start: self.points.len(), len: points.len(), found });
        self.points.extend_from_slice(points);
    }

    /// Becomes the sets `parts` one after another (each one's pairs sorting after the one before's), copied on the
    /// thread pool. The storage is kept from step to step at its last length, so a pile at rest, whose counts do not
    /// change, neither grows nor fills it: joining 40,000 points on one thread took a 10,000-box pile 0.3 ms.
    pub fn join(&mut self, parts: &[Self]) {
        let (pairs, points) = parts.iter().fold((0, 0), |(a, b), p| (a + p.pairs.len(), b + p.points.len()));
        self.pairs.resize(pairs, PairEntry::default());
        self.points.resize(points, ContactPoint::default());
        let mut jobs = Vec::with_capacity(parts.len());
        let (mut pair_rest, mut point_rest) = (self.pairs.as_mut_slice(), self.points.as_mut_slice());
        let mut offset = 0;
        for part in parts {
            let (pair_dst, pair_tail) = core::mem::take(&mut pair_rest).split_at_mut(part.pairs.len());
            let (point_dst, point_tail) = core::mem::take(&mut point_rest).split_at_mut(part.points.len());
            (pair_rest, point_rest) = (pair_tail, point_tail);
            jobs.push((pair_dst, point_dst, part, offset));
            offset += part.points.len();
        }
        jobs.into_par_iter().for_each(|(pair_dst, point_dst, part, offset)| {
            for (d, p) in pair_dst.iter_mut().zip(&part.pairs) {
                *d = PairEntry { start: p.start + offset, ..*p };
            }
            for (d, p) in point_dst.iter_mut().zip(&part.points) {
                *d = *p;
            }
        });
    }

    /// The touching pairs, in order.
    #[inline]
    pub fn pairs(&self) -> &[PairEntry] {
        &self.pairs
    }

    /// Every point, in pair order.
    #[inline]
    pub fn points(&self) -> &[ContactPoint] {
        &self.points
    }

    /// A pair's points.
    #[inline]
    pub fn points_of(&self, pair: &PairEntry) -> &[ContactPoint] {
        self.points.get(pair.start..pair.start + pair.len).unwrap_or(&[])
    }

    /// Every point, in pair order.
    #[inline]
    pub fn points_mut(&mut self) -> &mut [ContactPoint] {
        &mut self.points
    }

    /// Each pair with its own run of points, to change side by side: the runs lie one after another in pair order.
    pub fn runs_mut(&mut self) -> Vec<(&PairEntry, &mut [ContactPoint])> {
        let mut rest = self.points.as_mut_slice();
        let mut out = Vec::with_capacity(self.pairs.len());
        for p in &self.pairs {
            let n = p.len.min(rest.len());
            let (run, tail) = core::mem::take(&mut rest).split_at_mut(n);
            rest = tail;
            out.push((p, run));
        }
        out
    }

    /// The place of the first pair not before `(a, b)`.
    #[inline]
    pub fn lower_bound(&self, a: usize, b: usize) -> usize {
        self.pairs.partition_point(|p| (p.a, p.b) < (a, b))
    }

    /// Pair `(a, b)`'s points and how they were found, if it touches, looked for from place `at` onwards, which is
    /// moved past every pair before it: pairs asked for in order are found in one walk through the set, not a search
    /// each.
    #[inline]
    pub fn seek(&self, at: &mut usize, a: usize, b: usize) -> Option<(&[ContactPoint], Found)> {
        while self.pairs.get(*at).is_some_and(|p| (p.a, p.b) < (a, b)) {
            *at += 1;
        }
        self.pairs.get(*at).filter(|p| (p.a, p.b) == (a, b)).map(|p| (self.points_of(p), p.found))
    }

    /// The number of points.
    #[inline]
    pub fn point_count(&self) -> usize {
        self.points.len()
    }

    /// Keeps only the pairs `keep` accepts.
    pub fn retain(&mut self, mut keep: impl FnMut(usize, usize) -> bool) {
        let old = core::mem::take(self);
        for p in &old.pairs {
            if keep(p.a, p.b) {
                self.push(p.a, p.b, old.points_of(p), p.found);
            }
        }
    }
}
