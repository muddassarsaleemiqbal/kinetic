//! Which free trees are closed this substep: nothing outside them acts on them but uniform gravity, so that they keep
//! their momentum about their centre of mass exactly (`kn-articulation`, `closed.rs`, issue #91). Trees joined to each
//! other by loop joints alone are kept as one in `flight.rs`.

use kn_articulation::{JointPlace, Tree};
use kn_body::Place;
use kn_math::DVec3;

use crate::Scene;
use crate::rows::{Owner, Row, Side};

impl Scene<'_> {
    /// Marks each awake general tree [`Tree::closed`] or not, from this substep's rows and the forces held through its
    /// free motion. A tree is closed when it is free and more than one link, its links plain (no added mass or
    /// damping, a fluid's), carrying no load (whose mass the links' own leave out) and pushed by no applied force or
    /// moment (theirs or their riders'), and every row and held
    /// force on it is its own: a contact between two of its links, a loop joint, a stop or a joint's friction between
    /// two of them, a coupling whose joints are all its own. A static or sleeping body's side and an unused side are
    /// both [`Side::Still`], so a row is read by what it holds, not by its sides alone; a rope's span and an external
    /// row act from outside.
    ///
    /// [`Tree::closed`]: kn_articulation::Tree::closed
    pub(crate) fn mark_closed(&mut self, rows: &[Vec<Row>]) {
        let general = &self.lone.general_trees;
        let mut closed: Vec<bool> = self
            .trees
            .iter()
            .enumerate()
            .map(|(ti, t)| general.binary_search(&ti).is_ok() && !t.asleep && free_and_unpushed(t))
            .collect();
        for row in rows.iter().flatten() {
            let mut trees = row.sides.iter().filter_map(|s| match *s {
                Side::Body { tree, .. } | Side::Dof { tree, .. } => Some(tree),
                Side::Still => None,
            });
            let Some(first) = trees.next() else { continue };
            let one = trees.all(|t| t == first);
            if !(one && self.own_row(row, first)) {
                for s in &row.sides {
                    if let Side::Body { tree, .. } | Side::Dof { tree, .. } = *s
                        && let Some(c) = closed.get_mut(tree)
                    {
                        *c = false;
                    }
                }
            }
        }
        // A loop joint's force held through the free motion (`held.rs`) acts though its row may not stand this
        // substep, and a coupling's too.
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop && j.lambda_step > 0.0) {
            if self.tree_of(j.parent).is_none() || self.tree_of(j.parent) != self.tree_of(j.child) {
                for t in [self.tree_of(j.parent), self.tree_of(j.child)].into_iter().flatten() {
                    if let Some(c) = closed.get_mut(t) {
                        *c = false;
                    }
                }
            }
        }
        for (ci, c) in self.couplings.iter().enumerate() {
            if c.lambda == 0.0 && c.compliant.is_none() {
                continue;
            }
            if self.coupling_tree(ci).is_none() {
                for &(joint, _) in &c.terms {
                    if let Some(JointPlace::Tree { tree, .. }) = self.joints.get(joint).map(|j| j.place)
                        && let Some(slot) = closed.get_mut(tree)
                    {
                        *slot = false;
                    }
                }
            }
        }
        for (t, c) in self.trees.iter_mut().zip(closed) {
            t.closed = c;
        }
    }

    /// Whether a row whose sides are all on tree `tree` is the tree's own (see [`Scene::mark_closed`]).
    fn own_row(&self, row: &Row, tree: usize) -> bool {
        match row.owner {
            Owner::Contact { .. } => row.sides.iter().filter(|s| matches!(s, Side::Body { .. })).count() == 2,
            Owner::Loop { joint, .. }
            | Owner::Loose { joint, .. }
            | Owner::Limit { joint, .. }
            | Owner::JointFriction { joint, .. } => self
                .joints
                .get(joint)
                .is_some_and(|j| self.tree_of(j.parent) == Some(tree) && self.tree_of(j.child) == Some(tree)),
            Owner::Coupling(ci) => self.coupling_tree(ci) == Some(tree),
            Owner::Rope { .. } | Owner::External(_) => false,
        }
    }

    /// The tree a body is a link of (or rides on one of).
    pub(crate) fn tree_of(&self, body: usize) -> Option<usize> {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => Some(tree),
            _ => None,
        }
    }

    /// The one tree all of a coupling's joints are joints of, if there is one.
    pub(crate) fn coupling_tree(&self, ci: usize) -> Option<usize> {
        let c = self.couplings.get(ci)?;
        let mut trees = c.terms.iter().map(|&(joint, _)| match self.joints.get(joint).map(|j| j.place) {
            Some(JointPlace::Tree { tree, .. }) => Some(tree),
            _ => None,
        });
        let first = trees.next()??;
        trees.all(|t| t == Some(first)).then_some(first)
    }
}

/// Whether a tree is free, more than one link, and nothing but gravity pushes its links (see [`Scene::mark_closed`]).
fn free_and_unpushed(t: &Tree) -> bool {
    t.links.len() >= 2 && unpushed(t)
}

/// Whether a tree is free and nothing but gravity pushes its links.
pub(crate) fn unpushed(t: &Tree) -> bool {
    let still = |f: DVec3, m: DVec3| f == DVec3::ZERO && m == DVec3::ZERO;
    t.is_free()
        && t.links.iter().all(|l| {
            l.is_plain()
                && still(l.force, l.torque)
                && l.riders.iter().all(|r| still(r.force, r.torque) && r.load.is_none())
        })
}
