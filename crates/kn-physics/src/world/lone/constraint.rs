//! Which touching pairs the packed solver takes, its constraints of up to four points, their colours, and their
//! bundles of four.

use rayon::prelude::*;

use super::bundle::{Bundle, Head, Lanes, MAX_POINTS};
use super::wide::LANES;
use super::{Lone, STILL};
use crate::pose::Pose;
use crate::world::{JointPlace, Place, World};

/// Colours tried before a constraint goes to the overflow colour, which is solved in order on one thread.
const COLOURS: u32 = 48;

/// What a side of a touching pair is to the solvers.
enum Role {
    Still(Pose),
    Lone(u32),
    General,
}

impl World {
    fn role(&self, body: usize, lone: &Lone) -> Role {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Static(s)) => Role::Still(self.statics.get(s).copied().unwrap_or_default()),
            Some(Place::Link { tree, link }) => match self.trees.get(tree) {
                Some(t) if t.asleep => Role::Still(t.links.get(link).map_or(Pose::IDENTITY, |l| l.pose)),
                Some(_) => match lone.index.get(tree).copied() {
                    Some(i) if i != STILL => Role::Lone(i),
                    _ => Role::General,
                },
                None => Role::Still(Pose::IDENTITY),
            },
            _ => Role::Still(Pose::IDENTITY),
        }
    }

    /// Sorts the step's touching pairs between the packed solver (lone bodies against lone, still or static ones)
    /// and the general one, packs the former's constraints, and colours them.
    pub(crate) fn plan_lone(&mut self) {
        let mut lone = core::mem::take(&mut self.lone);
        lone.index.clear();
        lone.index.resize(self.trees.len(), STILL);
        lone.trees.clear();
        lone.general_trees.clear();
        lone.shared.clear();
        for (ti, t) in self.trees.iter().enumerate() {
            if t.asleep || t.links.is_empty() {
                continue;
            }
            if t.is_lone() {
                if let (Some(slot), Ok(i)) = (lone.index.get_mut(ti), u32::try_from(lone.trees.len())) {
                    *slot = i;
                }
                lone.trees.push(ti);
            } else {
                lone.general_trees.push(ti);
            }
        }
        lone.general.clear();
        let mut heads = Vec::new();
        let mut first = 0;
        for (pi, pair) in self.contacts.pairs().iter().enumerate() {
            let points = self.contacts.points_of(pair);
            let (count, friction) = (points.len(), points.first().map_or(0.0, |p| p.friction));
            match (self.role(pair.a, &lone), self.role(pair.b, &lone)) {
                (ra @ Role::General, rb) | (ra, rb @ Role::General) => {
                    lone.general.push(pi);
                    for r in [ra, rb] {
                        if let Role::Lone(i) = r
                            && let Ok(i) = usize::try_from(i)
                        {
                            lone.shared.push(i);
                        }
                    }
                }
                (Role::Still(_), Role::Still(_)) => {}
                (ra, rb) => {
                    let side = |r: &Role| match *r {
                        Role::Lone(i) => (i, Pose::IDENTITY),
                        Role::Still(p) => (STILL, p),
                        Role::General => (STILL, Pose::IDENTITY),
                    };
                    let ((a, pa), (b, pb)) = (side(&ra), side(&rb));
                    let still = if a == STILL { pa } else { pb };
                    // Runs of points sharing a normal (one manifold), at most four to a constraint.
                    let mut k = 0;
                    while let Some(p) = points.get(k) {
                        let same = points
                            .get(k..)
                            .map_or(0, |r| r.iter().take(MAX_POINTS).take_while(|q| q.normal == p.normal).count());
                        let n = same.max(1);
                        heads.push(Head { a, b, still, first: first + k, count: n, friction, n: p.normal });
                        k += n;
                    }
                }
            }
            first += count;
        }
        // A loop joint's rows are the general solver's, on whichever bodies it joins.
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            for body in [j.parent, j.child] {
                if let Role::Lone(i) = self.role(body, &lone)
                    && let Ok(i) = usize::try_from(i)
                {
                    lone.shared.push(i);
                }
            }
        }
        lone.shared.sort_unstable();
        lone.shared.dedup();
        lone.colour(&heads, self.contacts.point_count());
        self.lone = lone;
    }
}

impl Lone {
    /// Greedy colouring: each constraint takes the lowest colour neither of its bodies has yet, so no colour has
    /// two constraints on one body and a colour's constraints can be solved at once (Catto, "Solver2D", 2024, and
    /// Box2D v3's graph colouring). Constraints are then grouped by colour, keeping their order within it. It runs
    /// in order on one thread, so the colours never depend on the thread count.
    fn colour(&mut self, heads: &[Head], points: usize) {
        let mut used = vec![0_u64; self.trees.len()];
        let mask = |used: &[u64], i: u32| usize::try_from(i).ok().and_then(|i| used.get(i)).copied().unwrap_or(0);
        let mut colour_of = Vec::with_capacity(heads.len());
        let mut counts = vec![0_usize; usize::try_from(COLOURS).unwrap_or(0) + 1];
        for c in heads {
            let taken = mask(&used, c.a) | mask(&used, c.b);
            let colour = (!taken).trailing_zeros().min(COLOURS);
            if colour < COLOURS {
                for i in [c.a, c.b] {
                    if let Some(m) = usize::try_from(i).ok().and_then(|i| used.get_mut(i)) {
                        *m |= 1_u64 << colour;
                    }
                }
            }
            let colour = usize::try_from(colour).unwrap_or(0);
            colour_of.push(colour);
            if let Some(n) = counts.get_mut(colour) {
                *n += 1;
            }
        }
        // A counting sort by colour, stable.
        let mut starts = Vec::with_capacity(counts.len());
        let mut at = 0;
        for &n in &counts {
            starts.push(at);
            at += n;
        }
        let mut order = vec![0_usize; heads.len()];
        let mut next = starts.clone();
        for (i, &colour) in colour_of.iter().enumerate() {
            if let Some(slot) = next.get_mut(colour) {
                if let Some(dst) = order.get_mut(*slot) {
                    *dst = i;
                }
                *slot += 1;
            }
        }
        // Each colour's constraints four to a bundle, its last bundle part empty; the overflow colour's one to a
        // bundle, as its constraints may share bodies and are solved one after another.
        let last = counts.len().saturating_sub(1);
        let mut lanes: Vec<[Option<usize>; LANES]> = Vec::new();
        self.colours.clear();
        for (colour, (&s, &n)) in starts.iter().zip(&counts).enumerate() {
            if n == 0 {
                continue;
            }
            let first = lanes.len();
            let width = if colour == last { 1 } else { LANES };
            for chunk in order.get(s..s + n).unwrap_or(&[]).chunks(width) {
                let mut bundle = [None; LANES];
                for (slot, &i) in bundle.iter_mut().zip(chunk) {
                    *slot = Some(i);
                }
                lanes.push(bundle);
            }
            self.colours.push((first, lanes.len()));
        }
        self.overflow = counts.last().copied().unwrap_or(0) > 0;
        // The bundles are kept from step to step and only their heads written here: their points are all set by
        // `prepare`, and building them afresh wrote some 17 MB a step for a 10,000-box pile.
        self.bundles.resize(lanes.len(), Bundle::EMPTY);
        self.lanes.resize(lanes.len(), Lanes::default());
        self.bundles.par_iter_mut().zip(self.lanes.par_iter_mut()).zip(lanes.par_iter()).with_min_len(64).for_each(
            |((c, cold), lanes)| {
                for (lane, i) in lanes.iter().enumerate() {
                    c.set_head(cold, lane, i.and_then(|i| heads.get(i)));
                }
            },
        );
        // Each contact point's bundle, lane and place in it, for keeping the impulses.
        self.slots.clear();
        self.slots.resize(points, STILL);
        for (ci, lanes) in lanes.iter().enumerate() {
            for (lane, i) in lanes.iter().enumerate() {
                let Some(h) = i.and_then(|i| heads.get(i)) else { continue };
                for k in 0..h.count.min(MAX_POINTS) {
                    let slot = u32::try_from((ci * LANES + lane) * MAX_POINTS + k);
                    if let (Some(dst), Ok(v)) = (self.slots.get_mut(h.first + k), slot) {
                        *dst = v;
                    }
                }
            }
        }
    }
}
