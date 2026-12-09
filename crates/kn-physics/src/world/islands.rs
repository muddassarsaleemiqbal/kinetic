//! Islands: trees that move together because a coupling, a loop joint or a contact joins them. An island sleeps
//! only when all of it is still and wakes all at once (Catto, "Box2D", island sleeping), so a gear train never has
//! one shaft asleep, locked, while its neighbours turn.

use super::{JointPlace, World};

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
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            if let (Some(a), Some(b)) = (self.tree_of(j.parent), self.tree_of(j.child)) {
                sets.join(a, b);
            }
        }
        for &(a, b) in self.contacts.keys() {
            if let (Some(a), Some(b)) = (self.tree_of(a), self.tree_of(b)) {
                sets.join(a, b);
            }
        }
        (0..self.trees.len()).map(|t| sets.find(t)).collect()
    }
}
