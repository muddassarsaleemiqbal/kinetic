//! The step's contact points, flat: one sorted list of touching pairs, each naming its run of points in one shared
//! list. A map of pairs to vectors allocated twelve thousand small vectors and as many tree nodes every step for a
//! pile of boxes; this is two allocations, kept from step to step, and is built in parallel in pair order.

use rayon::prelude::*;

use crate::ContactPoint;

/// One touching pair: its bodies (lower index first), where its points are, and how its manifold was found.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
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
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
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

    /// Number of contact points in this pair's run.
    #[inline]
    pub fn len_points(&self) -> usize {
        self.len
    }
}

/// Every touching pair, sorted by `(a, b)`, and their points.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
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

    /// Replaces the runs at `runs` (sorted indices) by `fresh` (sorted pairs, none of them a pair outside `runs`): in
    /// place when `fresh` has the same pairs with as many points each, else by rebuilding the set in pair order into
    /// `spare` and swapping, `runs` then naming the fresh pairs' places. No point's offset outlives a change of
    /// counts.
    pub fn patch(&mut self, runs: &mut Vec<usize>, fresh: &Self, spare: &mut Self) {
        let same = runs.len() == fresh.pairs.len()
            && runs
                .iter()
                .zip(&fresh.pairs)
                .all(|(&i, p)| self.pairs.get(i).is_some_and(|old| (old.a, old.b, old.len) == (p.a, p.b, p.len)));
        if same {
            for (&i, p) in runs.iter().zip(&fresh.pairs) {
                let Some(dst) = self.pairs.get_mut(i) else { continue };
                dst.found = p.found;
                let (start, len) = (dst.start, dst.len);
                if let Some(to) = self.points.get_mut(start..start + len) {
                    to.copy_from_slice(fresh.points_of(p));
                }
            }
            return;
        }
        spare.pairs.clear();
        spare.points.clear();
        let mut placed = Vec::with_capacity(fresh.pairs.len());
        let mut old = runs.iter().copied().peekable();
        let mut add = fresh.pairs.iter().peekable();
        for (i, p) in self.pairs.iter().enumerate() {
            if old.next_if_eq(&i).is_some() {
                continue;
            }
            while let Some(q) = add.next_if(|q| (q.a, q.b) < (p.a, p.b)) {
                placed.push(spare.pairs.len());
                spare.push(q.a, q.b, fresh.points_of(q), q.found);
            }
            spare.push(p.a, p.b, self.points_of(p), p.found);
        }
        for q in add {
            placed.push(spare.pairs.len());
            spare.push(q.a, q.b, fresh.points_of(q), q.found);
        }
        core::mem::swap(self, spare);
        *runs = placed;
    }

    /// Every kept point's normal turned with its body a as it stands in `now`, its friction impulses carried onto it
    /// (`ContactPoint::turned_to`), as the narrow phase does for a manifold it keeps; pair by pair, side by side.
    pub fn turn_kept(&mut self, now: &[crate::Now]) {
        self.runs_mut().into_par_iter().with_min_len(256).for_each(|(p, run)| {
            let Some(na) = now.get(p.a) else { return };
            let Some(pose) = na.pose else { return };
            if !na.awake && run.first().is_some_and(|q| pose.rotation * q.local_n == q.normal) {
                return;
            }
            for point in run {
                let n = pose.rotation * point.local_n;
                if n != point.normal {
                    *point = point.turned_to(n);
                }
            }
        });
    }

    /// Turns kept points only for the sorted pair indices in `runs`, leaving all other pairs untouched.
    pub fn turn_kept_runs(&mut self, runs: &[usize], now: &[crate::Now]) {
        let mut out = Vec::with_capacity(runs.len());
        let mut rest = self.points.as_mut_slice();
        let mut cursor = 0_usize;
        for &idx in runs {
            let Some(p) = self.pairs.get(idx) else { continue };
            let skip = p.start.saturating_sub(cursor).min(rest.len());
            let (_, after_skip) = core::mem::take(&mut rest).split_at_mut(skip);
            let len = p.len.min(after_skip.len());
            let (run, tail) = after_skip.split_at_mut(len);
            rest = tail;
            cursor = p.start + len;
            out.push((p.a, run));
        }
        out.into_par_iter().with_min_len(128).for_each(|(a, run)| {
            let Some(na) = now.get(a) else { return };
            let Some(pose) = na.pose else { return };
            if !na.awake && run.first().is_some_and(|q| pose.rotation * q.local_n == q.normal) {
                return;
            }
            for point in run {
                let n = pose.rotation * point.local_n;
                if n != point.normal {
                    *point = point.turned_to(n);
                }
            }
        });
    }

    /// Has every pair of `body` found afresh at the next search, wherever it stands: its surface has changed. Its points'
    /// impulses stay to start the next ones.
    pub fn stale(&mut self, body: usize) {
        for p in self.pairs.iter_mut().filter(|p| p.a == body || p.b == body) {
            p.found.reach = f64::NEG_INFINITY;
        }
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

    /// Keeps, of each pair `of` gives a test for, only the points that pass it, and every point of the other pairs;
    /// whether any went.
    pub fn sift<K: Fn(&ContactPoint) -> bool>(&mut self, of: impl Fn(usize, usize) -> Option<K>) -> bool {
        let fails = |p: &PairEntry| of(p.a, p.b).is_some_and(|keep| !self.points_of(p).iter().all(keep));
        if !self.pairs.iter().any(fails) {
            return false;
        }
        let old = core::mem::take(self);
        let mut kept = Vec::new();
        for p in &old.pairs {
            kept.clear();
            let points = old.points_of(p);
            match of(p.a, p.b) {
                Some(keep) => kept.extend(points.iter().filter(|c| keep(c)).copied()),
                None => kept.extend_from_slice(points),
            }
            self.push(p.a, p.b, &kept, p.found);
        }
        true
    }

    /// This set's pairs and `other`'s, its bodies renumbered by `map` (a pair with a body `map` gives no number is
    /// dropped), in one sorted set, for two worlds joined into one. `None` when `map` would swap a pair's sides: a
    /// manifold is kept from its lower body's side ([`Found::relative`]), so its sides cannot be swapped.
    #[must_use]
    pub fn merged(&self, other: &Self, map: impl Fn(usize) -> Option<usize>) -> Option<Self> {
        let mut all: Vec<(usize, usize, &[ContactPoint], Found)> =
            self.pairs.iter().map(|p| (p.a, p.b, self.points_of(p), p.found)).collect();
        for p in &other.pairs {
            let (Some(a), Some(b)) = (map(p.a), map(p.b)) else { continue };
            if a >= b {
                return None;
            }
            all.push((a, b, other.points_of(p), p.found));
        }
        all.sort_by_key(|e| (e.0, e.1));
        let mut out = Self::default();
        for (a, b, points, found) in all {
            out.push(a, b, points, found);
        }
        Some(out)
    }
}
