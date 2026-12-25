//! Contacts taken away by hand, not by motion: two bodies told not to touch, or one put somewhere else. What rested by
//! them asleep has lost what held it, and nothing awake touches it to wake it, so it is woken here (a removed body's
//! neighbours are, `edit.rs`).

use kn_body::Place;

use super::World;

impl World {
    /// Drops every contact between two bodies `stays` says no to, waking both their trees.
    pub(super) fn drop_contacts(&mut self, stays: impl Fn(usize, usize) -> bool) {
        let gone: Vec<usize> =
            self.contacts.pairs().iter().filter(|p| !stays(p.a, p.b)).flat_map(|p| [p.a, p.b]).collect();
        if gone.is_empty() {
            return;
        }
        for body in gone {
            self.wake_tree_of(body);
        }
        self.contacts.retain(stays);
    }

    /// Wakes the tree body `body` is on, as something acting on it from outside does.
    pub(super) fn wake_tree_of(&mut self, body: usize) {
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        if let Some(t) = self.tree_of(body).and_then(|t| self.trees.get_mut(t)) {
            t.asleep = false;
            t.still_time = 0.0;
            t.poked = true;
        }
    }

    /// Wakes every sleeping tree with a body at or near fixed body `body`: put there by hand, it may stand in them, and
    /// a fixed body wakes nothing by touching it.
    pub(super) fn wake_beside(&mut self, body: usize) {
        let Some([low, high]) = self.round(body) else { return };
        let near: Vec<usize> = (0..self.bodies.len())
            .filter(|&b| match self.bodies.get(b).map(|e| e.place) {
                Some(Place::Link { tree, .. }) => self.trees.get(tree).is_some_and(|t| t.asleep),
                _ => false,
            })
            .filter(|&b| self.round(b).is_some_and(|[l, h]| l.cmple(high).all() && low.cmple(h).all()))
            .collect();
        for b in near {
            self.wake_tree_of(b);
        }
    }
}
