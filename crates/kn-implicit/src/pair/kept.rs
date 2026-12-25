//! A pair's manifold kept from one step to the next while its two bodies move little relative to each other, so the
//! next step finds its points from the poses instead of colliding the shapes again (Jolt's body-pair cache; Bullet's
//! persistent manifolds, Coumans; as `kn-contact`'s narrow phase keeps a pair's, `narrow.rs`).
//!
//! A pair's manifold is found out to `margin + KEEP_SLACK`, each point on each body in that body's own axes, and the
//! normal in the first body's. While no point of the second body has moved by more than `δ = |Δt| + θ r_b` relative to
//! the first since then (`Δt` the change of its origin in the first's axes, `θ` of its turn, `r_b` its farthest point
//! from its origin), every point now within the margin was within `margin + δ ≤ margin + KEEP_SLACK` then, so it was
//! found: the kept manifold holds every point the step needs. Each step its points are placed on the bodies where they
//! stand and their separations found afresh along the normal turned with the first body.

use kn_math::{DQuat, DVec3};

use crate::body::Body;

/// How much farther than the margin a pair's manifold is found (m), so that it can be kept while the pair moves less
/// than this relative to each other: `kn-contact`'s slack.
pub(super) const KEEP_SLACK: f64 = 0.002;

/// A kept pair: its bodies, the second's pose in the first's axes when its manifold was found, and its patches.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Pair {
    a: usize,
    b: usize,
    at: (DVec3, DQuat),
    patches: (usize, usize),
}

/// A kept patch: its normal in the first body's axes, its friction coefficient and its points.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Patch {
    pub(super) n: DVec3,
    pub(super) friction: f64,
    points: (usize, usize),
}

/// The step's kept manifolds, pair by pair in the order they were found (sorted, as the broad phase's pairs are).
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Kept {
    pairs: Vec<Pair>,
    patches: Vec<Patch>,
    /// Each point on the first body in its axes and on the second in its.
    points: Vec<(DVec3, DVec3)>,
}

/// Body `b`'s pose in body `a`'s axes: its origin and its turn.
pub(super) fn relative(a: &Body, b: &Body) -> (DVec3, DQuat) {
    let inv = a.q.conjugate();
    (inv * (b.x - a.x), inv * b.q)
}

impl Kept {
    /// Forgets the manifolds of body `i`'s pairs: its shape is another.
    pub(super) fn forget(&mut self, i: usize) {
        for p in self.pairs.iter_mut().filter(|p| p.a == i || p.b == i) {
            p.at.0 = DVec3::NAN;
        }
    }

    /// Forgets every pair.
    pub(super) fn clear(&mut self) {
        self.pairs.clear();
        self.patches.clear();
        self.points.clear();
    }

    /// Carries pair `(a, b)` using a monotonic cursor over sorted `self.pairs` (O(1) amortized in `detect`).
    pub(super) fn carry_sorted(
        &self,
        cursor: &mut usize,
        (a, b): (usize, usize),
        at: (DVec3, DQuat),
        reach: f64,
        into: &mut Self,
    ) -> bool {
        while let Some(p) = self.pairs.get(*cursor) {
            if (p.a, p.b) >= (a, b) {
                break;
            }
            *cursor += 1;
        }
        let Some(old) = self.pairs.get(*cursor).filter(|p| p.a == a && p.b == b) else {
            return false;
        };
        *cursor += 1;
        self.carry_entry(old, at, reach, into)
    }

    /// Carries pair `(a, b)`, its second body now at `at` in the first's axes and reaching `reach` from its origin,
    /// into `into` if it was kept here and has moved no more than [`KEEP_SLACK`] since its manifold was found; whether
    /// it was.
    #[cfg(test)]
    pub(super) fn carry(&self, (a, b): (usize, usize), at: (DVec3, DQuat), reach: f64, into: &mut Self) -> bool {
        let Ok(i) = self.pairs.binary_search_by(|p| (p.a, p.b).cmp(&(a, b))) else { return false };
        let Some(old) = self.pairs.get(i) else { return false };
        self.carry_entry(old, at, reach, into)
    }

    #[inline]
    fn carry_entry(&self, old: &Pair, at: (DVec3, DQuat), reach: f64, into: &mut Self) -> bool {
        // `θ ≤ π sin(θ/2)` on [0, π], and `sin(θ/2)` is the turn's quaternion's vector part.
        let turn = (at.1 * old.at.1.conjugate()).xyz().length();
        let moved = (at.0 - old.at.0).length() + core::f64::consts::PI * turn * reach;
        if moved.is_nan() || moved > KEEP_SLACK {
            return false;
        }
        into.begin(old.a, old.b, old.at);
        for p in self.patches.get(old.patches.0..old.patches.1).unwrap_or(&[]) {
            into.patch(p.n, p.friction, self.points.get(p.points.0..p.points.1).unwrap_or(&[]).iter().copied());
        }
        into.end();
        true
    }

    /// Starts pair `(a, b)`, its manifold found with the second body at `at` in the first's axes.
    pub(super) fn begin(&mut self, a: usize, b: usize, at: (DVec3, DQuat)) {
        let start = self.patches.len();
        self.pairs.push(Pair { a, b, at, patches: (start, start) });
    }

    /// Adds a patch to the pair begun last: its normal in the first body's axes, its friction and its points.
    pub(super) fn patch(&mut self, n: DVec3, friction: f64, points: impl Iterator<Item = (DVec3, DVec3)>) {
        let start = self.points.len();
        self.points.extend(points);
        self.patches.push(Patch { n, friction, points: (start, self.points.len()) });
    }

    /// Ends the pair begun last.
    pub(super) fn end(&mut self) {
        let end = self.patches.len();
        if let Some(p) = self.pairs.last_mut() {
            p.patches.1 = end;
        }
    }

    /// The last pair's patches, each with its points.
    pub(super) fn last(&self) -> impl Iterator<Item = (Patch, &[(DVec3, DVec3)])> {
        let (s, e) = self.pairs.last().map_or((0, 0), |p| p.patches);
        self.patches
            .get(s..e)
            .unwrap_or(&[])
            .iter()
            .map(|p| (*p, self.points.get(p.points.0..p.points.1).unwrap_or(&[])))
    }
}

#[cfg(test)]
mod tests;
