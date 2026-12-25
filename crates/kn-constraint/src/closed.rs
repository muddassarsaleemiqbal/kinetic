//! Which free trees are closed this substep: nothing outside them acts on them but uniform gravity, so that they keep
//! their momentum about their centre of mass exactly (`kn-articulation`, `closed.rs`, issue #91). Trees joined to each
//! other by loop joints alone are kept as one in `flight.rs`.

use kn_articulation::{JointPlace, Tree};
use kn_math::DVec3;

use rayon::prelude::*;

use crate::Scene;
use crate::home::islands_a_task;
use crate::part::Islands;
use crate::rows::{Owner, Row, Side, row_trees};
use crate::view::View;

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
    pub(crate) fn mark_closed(&mut self, islands: &Islands) {
        let general = &self.lone.is_general;
        let mut closed: Vec<bool> = self
            .trees
            .iter()
            .enumerate()
            .map(|(ti, t)| general.get(ti) == Some(&true) && !t.asleep && free_and_unpushed(t))
            .collect();
        let is_closed = |t: usize| closed.get(t).copied().unwrap_or(false);
        let (scene, counts) = (&*self, islands.count(is_closed));
        let acted: Vec<usize> = (islands.rows.par_iter().with_min_len(islands_a_task(&islands.rows)).zip(&counts))
            .map(|(rows, &count)| acted_on(scene, rows, is_closed, count))
            .flatten_iter()
            .collect();
        let sprung = islands.sprung.iter().flatten().map(crate::springs::Sprung::tree);
        for t in acted.into_iter().chain(self.joined_outside()).chain(sprung) {
            if let Some(c) = closed.get_mut(t) {
                *c = false;
            }
        }
        for (t, c) in self.trees.iter_mut().zip(closed) {
            t.closed = c;
        }
    }

    /// The trees that a loop joint or a coupling with another tree, or with the world, holds. A loop joint's force held through the
    /// free motion (`held.rs`) acts though its row may not stand this substep, and a coupling's too.
    pub(crate) fn joined_outside(&self) -> Vec<usize> {
        let mut out = Vec::new();
        for j in self.loop_joints().filter(|j| j.lambda_step > 0.0) {
            let (parent, child) = (self.tree_of(j.parent), self.tree_of(j.child));
            if parent.is_none() || parent != child {
                out.extend(parent.into_iter().chain(child));
            }
        }
        for (ci, c) in self.couplings.iter().enumerate() {
            if c.lambda == 0.0 && c.compliant.is_none() || self.coupling_tree(ci).is_some() {
                continue;
            }
            let of = |&(joint, _): &(usize, f64)| match self.joints.get(joint).map(|j| j.place) {
                Some(JointPlace::Tree { tree, .. }) => Some(tree),
                _ => None,
            };
            out.extend(c.terms.iter().filter_map(of));
        }
        out
    }
}

/// The trees of an island that are `closed` so far, `count` of them, and that one of its `rows` acts on from outside. The rows are
/// read until none of its trees is left.
pub(crate) fn acted_on(view: &impl View, rows: &[Row], closed: impl Fn(usize) -> bool, count: usize) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::new();
    for row in rows {
        if out.len() >= count {
            break;
        }
        let [a, b, c] = row_trees(row);
        let Some(first) = a.or(b).or(c) else { continue };
        if [b, c].into_iter().flatten().all(|t| t == first) && own_row(view, row, first) {
            continue;
        }
        for t in [a, b, c].into_iter().flatten().filter(|&t| closed(t)) {
            if !out.contains(&t) {
                out.push(t);
            }
        }
    }
    out
}

/// Whether a row whose sides are all on tree `tree` is the tree's own (see [`Scene::mark_closed`]).
fn own_row(view: &impl View, row: &Row, tree: usize) -> bool {
    match row.owner {
        Owner::Contact { .. } => row.sides.iter().filter(|s| matches!(s, Side::Body { .. })).count() == 2,
        Owner::Loop { joint, .. }
        | Owner::Loose { joint, .. }
        | Owner::Limit { joint, .. }
        | Owner::JointFriction { joint, .. } => view
            .joints()
            .get(joint)
            .is_some_and(|j| view.tree_of(j.parent) == Some(tree) && view.tree_of(j.child) == Some(tree)),
        Owner::Coupling(ci) => view.coupling_tree(ci) == Some(tree),
        Owner::Rope { .. } | Owner::External(_) => false,
    }
}

/// Whether a tree is free, more than one link, and nothing but gravity pushes its links (see [`Scene::mark_closed`]).
pub(crate) fn free_and_unpushed(t: &Tree) -> bool {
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
