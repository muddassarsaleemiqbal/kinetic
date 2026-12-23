//! A tree's joint rows in blocks by branch, solved one after another (`docs/decisions.md`, §22).
//!
//! Every joint row of one tree once formed one block, solved exactly: scene A's machine was one block of 154 rows
//! (its knuckle arms' pinned cylinders, its boom's, its slings', its stops and seal friction, its ropes), factorised
//! densely at every pass. But the arms on a carrier couple only through the carrier: an impulse in one arm moves
//! another only by moving the carrier, by about the arm's share of the momentum the carrier carries. So a branch of
//! a tree, a child of its root and everything under it, has blocks of its own where it is light against the rest of
//! the tree, and the blocks are solved one after another in a fixed order, each from the velocities the blocks
//! before it left: block Gauss-Seidel between branches, exact within each (the trunk's coupling taken iteratively,
//! as Mukherjee and Anderson's divide-and-conquer splits a tree at its joints; "An orthogonal complement based
//! divide-and-conquer algorithm for constrained multibody systems", *Nonlinear Dynamics* 48, 2007).
//!
//! That bound holds for rows inside the tree, whose impulses on a branch the branch passes to the root only by its own
//! change of momentum. A row that pushes on a branch from outside its tree (the world, a static or sleeping body,
//! another tree) passes its impulse through the branch's joint to the whole tree: a hub's spring on the ground carries
//! the chassis, and solved apart it left the chassis a steady false rate at rest (#125). A branch such a row stands on
//! stays in its tree's whole block.
//!
//! A stiff spring among the rows (`external.rs`, `STIFF`) keeps its whole tree in one block too: what the split leaves of one
//! branch's push on another is a small speed, and to such a spring a large force. A weight met its stop while a
//! geared arm beside it rang on a spring of 893 radians a substep: the stop's push, solved after, left the spring
//! 4.2 mm off its rest, with 266 kJ in it where the whole linkage had held 33 (decisions §865).
//!
//! The split depends only on the model (the tree's topology, its links' masses and the rows on them), and the blocks
//! are solved in the order of their first rows, so the result is the same on one thread or many. It differs from one
//! exact block by what the branches' coupling through the root leaves after a pass; `kn-physics`'s tests bound it.

use std::collections::{BTreeMap, BTreeSet};

use kn_articulation::{ExternalKind, Parent, Tree};

use crate::external::STIFF;
use crate::part::Part;
use crate::rows::{Kind, Owner, Row, Side};

/// A branch has blocks of its own when its mass is at most this share of the rest of its tree's: an impulse on it
/// then moves the rest, and so the other branches, by at most about a fifth of the velocity it gives the branch.
pub(super) const LIGHT_BRANCH: f64 = 0.25;

/// Where a block key's rows may stand: a tree and a branch (its head link, or `usize::MAX` for the tree's root and
/// every branch too heavy to stand apart), or a rope.
pub(super) type Key = (usize, usize);

/// The key of a tree's root, and of a rope (keyed past every tree, so its spans share a block, `tie.rs`).
const WHOLE: usize = usize::MAX;

/// Each link's branch key in one tree: its branch's head, or [`WHOLE`].
fn branch_keys(tree: &Tree) -> Vec<usize> {
    let n = tree.links.len();
    let mut head = vec![0; n];
    for (i, l) in tree.links.iter().enumerate() {
        let h = match l.parent {
            Parent::Link(0) | Parent::Free | Parent::World(_) => i,
            Parent::Link(p) => head.get(p).copied().unwrap_or(i),
        };
        if let Some(slot) = head.get_mut(i) {
            *slot = h;
        }
    }
    let total: f64 = tree.links.iter().map(|l| l.mass).sum();
    let mut branch_mass = vec![0.0; n];
    for (l, &h) in tree.links.iter().zip(&head) {
        if let Some(m) = branch_mass.get_mut(h) {
            *m += l.mass;
        }
    }
    head.iter()
        .enumerate()
        .map(|(i, &h)| {
            let m = branch_mass.get(h).copied().unwrap_or(total);
            // The root itself, and a branch too heavy against the rest of its tree, are the tree's whole block.
            if i == 0 || h == 0 || m > LIGHT_BRANCH * (total - m) { WHOLE } else { h }
        })
        .collect()
}

/// Whether `row` pushes on `tree` from outside it, so its impulse reaches the whole tree: unless every side it has is
/// on `tree` and it acts between two of its bodies, or only on joints between links, its push comes from elsewhere.
fn from_outside(row: &Row, tree: usize, parent_of: impl Fn(usize) -> Option<Parent>) -> bool {
    let (mut bodies, mut inner) = (0, true);
    for s in &row.sides {
        match *s {
            Side::Still => {}
            Side::Body { tree: t, .. } if t == tree => bodies += 1,
            Side::Dof { tree: t, link, .. } if t == tree => {
                inner &= matches!(parent_of(link), Some(Parent::Link(_)));
            }
            Side::Body { .. } | Side::Dof { .. } => inner = false,
        }
    }
    !inner || bodies == 1
}

impl Part<'_> {
    /// A link's branch key: its branch's head, or [`WHOLE`] (always when `split` is off).
    fn branch_of(&self, tree: usize, link: usize, split: bool, cache: &mut BTreeMap<usize, Vec<usize>>) -> usize {
        if !split {
            return WHOLE;
        }
        let keys = cache.entry(tree).or_insert_with(|| self.trees.get(tree).map_or_else(Vec::new, branch_keys));
        keys.get(link).copied().unwrap_or(WHOLE)
    }

    /// Whether a row is an external spring too stiff for the substep to follow on what it moves ([`STIFF`]): one block's leftover speed
    /// `δ` on another branch's spring moves it `h δ` in the projection, and leaves `(ω h)²` times that speed's energy in it.
    fn is_stiff(&self, row: &Row) -> bool {
        let Kind::External { kind: ExternalKind::Compliant { stiffness, .. }, .. } = row.kind else { return false };
        let gives = self.immutable_matrix(core::slice::from_ref(row), vec![0]).a.first().copied().unwrap_or(0.0);
        self.h * self.h * stiffness * gives > STIFF
    }

    /// The branches a row of `rows` pushes on from outside their tree ([`from_outside`]), and those of a tree that a
    /// stiff spring stands on ([`Part::is_stiff`]), which stay in their trees' whole blocks.
    pub(super) fn loaded_branches<'r>(
        &self,
        rows: impl Iterator<Item = &'r Row>,
        split: bool,
        cache: &mut BTreeMap<usize, Vec<usize>>,
    ) -> BTreeSet<Key> {
        let mut out = BTreeSet::new();
        if !split {
            return out;
        }
        for row in rows {
            if self.is_stiff(row) {
                for tree in crate::rows::row_trees(row).into_iter().flatten() {
                    let keys =
                        cache.entry(tree).or_insert_with(|| self.trees.get(tree).map_or_else(Vec::new, branch_keys));
                    out.extend(keys.iter().filter(|&&k| k != WHOLE).map(|&k| (tree, k)));
                }
            }
            for s in &row.sides {
                let (Side::Body { tree, link, .. } | Side::Dof { tree, link, .. }) = *s else { continue };
                let parent_of = |link: usize| self.trees.get(tree).and_then(|t| t.links.get(link)).map(|l| l.parent);
                if from_outside(row, tree, parent_of) {
                    let branch = self.branch_of(tree, link, split, cache);
                    if branch != WHOLE {
                        out.insert((tree, branch));
                    }
                }
            }
        }
        out
    }

    /// The keys a row stands on: each side's tree and branch (only its tree's when `split` is off, or when its branch
    /// is `loaded`), and its rope.
    pub(super) fn row_keys(
        &self,
        row: &Row,
        split: bool,
        loaded: &BTreeSet<Key>,
        cache: &mut BTreeMap<usize, Vec<usize>>,
    ) -> Vec<Key> {
        let mut out = Vec::with_capacity(3);
        for s in &row.sides {
            let (Side::Body { tree, link, .. } | Side::Dof { tree, link, .. }) = *s else { continue };
            let branch = self.branch_of(tree, link, split, cache);
            out.push((tree, if loaded.contains(&(tree, branch)) { WHOLE } else { branch }));
        }
        if let Owner::Rope { rope, .. } = row.owner {
            out.push((WHOLE, rope));
        }
        out
    }
}
