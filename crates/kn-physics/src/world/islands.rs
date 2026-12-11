//! Islands: trees that move together because a coupling, a loop joint or a contact that pushes joins them. An island sleeps
//! only when all of it is still and wakes all at once (Catto, "Box2D", island sleeping), so a gear train never has
//! one shaft asleep, locked, while its neighbours turn.

use rayon::prelude::*;

use super::World;
use kn_articulation::JointPlace;

/// Union-find over tree indices.
struct Sets(Vec<usize>);

impl Sets {
    fn find(&mut self, mut i: usize) -> usize {
        while let Some(&p) = self.0.get(i) {
            if p == i {
                break;
            }
            // Path halving.
            let grand = self.0.get(p).copied().unwrap_or(p);
            if let Some(slot) = self.0.get_mut(i) {
                *slot = grand;
            }
            i = grand;
        }
        i
    }

    fn join(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        // The lower index is the root, so the result does not depend on the order of joins.
        let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
        if let Some(slot) = self.0.get_mut(hi) {
            *slot = lo;
        }
    }
}

impl World {
    /// Each tree's island, named by its lowest tree index.
    pub(crate) fn islands(&self) -> Vec<usize> {
        let mut sets = Sets((0..self.trees.len()).collect());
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
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            if let (Some(a), Some(b)) = (self.tree_of(j.parent), self.tree_of(j.child)) {
                sets.join(a, b);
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
            sets.join(a, b);
        }
        (0..self.trees.len()).map(|t| sets.find(t)).collect()
    }
}
