//! Which rows on bodies hold their force through the free motion, with the loops that carry it on.
//!
//! A loop joint's force is held through the free motion (`held.rs`). What it carries on a car is mostly a tyre's push on
//! its wheel's carrier, and that came in as a row, after the free motion: the held loops then pushed the carrier back
//! against nothing, and turned it a milliradian or two in each before the rows turned it back. The rows were solved
//! there, at an axle that far off, and a spinning wheel's momentum goes with its axle: 0.15 N·m·s a step on each wheel of
//! a car at 10 m/s in a bend, 36 N·m that no road gave, for the rack to bear. It turned 6 % too sharply at 240 Hz, 3 % at
//! 480 and 0.4 % at 1,920. So such a row's force is held too, as far as it persisted, as the loop's is.
//!
//! Only on a tree with a loop, and only where nothing else bears on that tree from outside: a contact's push and a
//! rope's are not held, and a muscle's held alone drove a standing foot into the floor (decisions §865).

use kn_articulation::{ExternalEntry, ExternalKind, ExternalSide};
use kn_body::{BodyEntry, Place};

use crate::Scene;

impl Scene<'_> {
    /// Says which rows on bodies alone hold their force through the free motion (module documentation).
    ///
    /// Returns which trees those are, for [`shoves`] to say it of each row.
    pub(crate) fn shoved_trees(&self) -> Vec<bool> {
        let mut loops = vec![false; self.trees.len()];
        if self.lone.roster.loops.is_empty() {
            return loops;
        }
        for j in self.loop_joints().filter(|j| j.lambda_step > 0.0) {
            for tree in [j.parent, j.child].into_iter().filter_map(|b| tree_of(self.bodies, b)) {
                if let Some(l) = loops.get_mut(tree) {
                    *l = true;
                }
            }
        }
        let touching = self.contacts.pairs().iter().filter(|p| !self.contacts.points_of(p).is_empty());
        let borne = touching.flat_map(|p| [p.a, p.b]).chain(self.ropes.iter().flat_map(|r| &r.nodes).map(|n| n.body));
        for tree in borne.filter_map(|b| tree_of(self.bodies, b)) {
            if let Some(l) = loops.get_mut(tree) {
                *l = false;
            }
        }
        loops
    }
}

/// Whether external row `e` acts on bodies alone that carry on with their loops ([`Scene::shoved_trees`]).
pub(crate) fn shoves(e: &ExternalEntry, bodies: &[BodyEntry], loops: &[bool]) -> bool {
    let mut trees = e.sides.iter().flatten().map(|s| match *s {
        ExternalSide::Body { body, .. } => tree_of(bodies, body).map(|t| loops.get(t).copied()),
        ExternalSide::Dof { .. } => Some(Some(false)),
    });
    e.sides.iter().flatten().any(|s| matches!(s, ExternalSide::Body { .. }))
        && trees.all(|t| t.is_none_or(|l| l == Some(true)))
        && !matches!(e.kind, ExternalKind::Crush { .. })
}

/// The tree body `body` is a link of.
fn tree_of(bodies: &[BodyEntry], body: usize) -> Option<usize> {
    match bodies.get(body).map(|b| b.place) {
        Some(Place::Link { tree, .. }) => Some(tree),
        _ => None,
    }
}
