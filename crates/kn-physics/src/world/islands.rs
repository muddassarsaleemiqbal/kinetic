//! Islands: trees that move together because a coupling, a loop joint or a contact that pushes joins them. An island sleeps
//! only when all of it is still and wakes all at once (Catto, "Box2D", island sleeping), so a gear train never has
//! one shaft asleep, locked, while its neighbours turn.

use rayon::prelude::*;

use super::World;
use kn_articulation::JointPlace;

impl World {
    /// The loop joints: the step's, where its roster stands ([`kn_constraint::Roster`]), else looked for among all.
    pub(crate) fn loops(&self) -> impl Iterator<Item = &kn_articulation::JointEntry> {
        let roster = &self.lone.roster;
        let known = roster.called.then(|| roster.loops.iter().filter_map(|&ji| self.joints.get(ji)));
        let all = (!roster.called).then_some(&self.joints);
        known.into_iter().flatten().chain(all.into_iter().flatten()).filter(|j| j.place == JointPlace::Loop)
    }

    /// Each tree's island, named by its lowest tree index.
    pub(crate) fn islands(&self) -> Vec<usize> {
        self.islands_joined(|_, _| true)
    }

    /// Each tree's island as [`World::islands`] finds it, but joined through a pushing contact only where `contact`
    /// allows its two trees (`sleep.rs`: none, for link groups).
    pub(crate) fn islands_joined(&self, contact: impl Fn(usize, usize) -> bool) -> Vec<usize> {
        let mut sets = kn_math::UnionFind::new(self.trees.len());
        for c in &self.couplings {
            let trees: Vec<usize> = c
                .terms
                .iter()
                .filter_map(|&(j, _)| match self.joints.get(j).map(|e| e.place) {
                    Some(JointPlace::Tree { tree, .. }) => Some(tree),
                    _ => None,
                })
                .collect();
            for pair in trees.windows(2) {
                if let [a, b] = *pair {
                    sets.join(a, b);
                }
            }
        }
        for r in &self.ropes {
            let trees: Vec<usize> = r.nodes.iter().filter_map(|n| self.tree_of(n.body)).collect();
            for pair in trees.windows(2) {
                if let [a, b] = *pair {
                    sets.join(a, b);
                }
            }
        }
        for j in self.loops() {
            if let (Some(a), Some(b)) = (self.tree_of(j.parent), self.tree_of(j.child)) {
                sets.join(a, b);
            }
        }
        if self.lone.roster.stands(self.structure()) {
            for [a, b] in self.lone.roster.across() {
                sets.join(a, b);
            }
        } else {
            for ei in 0..self.externals.len() {
                let mut trees = self.trees_under(ei).into_iter().flatten();
                if let Some(first) = trees.next() {
                    trees.for_each(|other| {
                        sets.join(first, other);
                    });
                }
            }
        }
        // Only a contact that pushed joins its bodies: a speculative point across a gap carries no impulse and
        // couples nothing, as Box2D joins islands only through touching contacts. Joining through it made a grid
        // of crates 4 cm apart one island that slept only when every crate was still at once.
        // The pairs that pushed, found on the thread pool (each is a look at two bodies, scattered in memory), then
        // joined in order.
        let pushed: Vec<(usize, usize)> = self
            .contacts
            .pairs()
            .par_iter()
            .with_min_len(512)
            .filter(|pair| self.contacts.points_of(pair).iter().any(|p| p.lambda_n > 0.0))
            .filter_map(|pair| self.now(pair.a).tree.zip(self.now(pair.b).tree))
            .collect();
        for (a, b) in pushed {
            if contact(a, b) {
                sets.join(a, b);
            }
        }
        (0..self.trees.len()).map(|t| sets.find(t)).collect()
    }
}
