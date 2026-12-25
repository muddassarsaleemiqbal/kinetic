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
//! A spring among the rows that beats once a radian of the substep or faster ([`TOGETHER`]) keeps a tree that hangs from the
//! world in one block too, and any tree from five on: what the split leaves of one branch's push on another is a small speed,
//! and to such a spring a large force. A weight met its stop while a geared arm beside it rang on a spring of 893 radians a substep: the stop's push, solved after, left the
//! spring 4.2 mm off its rest, with 266 kJ in it where the whole linkage had held 33 (decisions §865). Nor need it be too stiff
//! for the substep to follow: a slide ran into its stop at 6 m/s on an arm that a spring of 3.4 radians held, the spring was
//! solved for an arm that stood, and the arm came back at five times the speed that the blow had given it (decisions §1227).
//!
//! The split depends only on the model (the tree's topology, its links' masses and the rows on them), and the blocks
//! are solved in the order of their first rows, so the result is the same on one thread or many. It differs from one
//! exact block by what the branches' coupling through the root leaves after a pass; `kn-physics`'s tests bound it.

use std::collections::{BTreeMap, BTreeSet};

use kn_articulation::{ExternalKind, JointKind, Link, Parent, Tree};

use crate::external::STIFF;
use crate::part::Part;
use crate::rows::{Kind, Owner, Row, Side};

/// A branch has blocks of its own when its mass is at most this share of the rest of its tree's: an impulse on it
/// then moves the rest, and so the other branches, by at most about a fifth of the velocity it gives the branch.
pub(super) const LIGHT_BRANCH: f64 = 0.25;

/// `(ω h)²` of a spring from which its tree's branches are solved together: 1 radian a substep. A speed `δ` that the split leaves
/// on its row moves it `h δ`, its force there changes that speed by `(ω h)² δ`: below 1 the error shrinks, above it grows.
///
/// So on a tree that hangs from the world. One that nothing holds, a vehicle or a person, is solved together from [`STIFF`] on
/// alone: none was found that wanted it sooner, and a person stands on ankles that beat at 2.8 radians.
const TOGETHER: f64 = 1.0;

/// Where a block key's rows may stand: a tree and a branch (its head link, or `usize::MAX` for the tree's root and
/// every branch too heavy to stand apart), or a rope.
pub(super) type Key = (usize, usize);

/// Trees' links' branch keys, found when first asked for: the part's own by their slots, and any other's by its number.
#[derive(Default)]
pub(super) struct Branches {
    own: Vec<Option<Vec<usize>>>,
    others: BTreeMap<usize, Vec<usize>>,
}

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
    let turns = hinged(tree, &head);
    head.iter()
        .enumerate()
        .map(|(i, &h)| {
            let m = branch_mass.get(h).copied().unwrap_or(total);
            // The root itself, and a branch too heavy against the rest of its tree, are the tree's whole block.
            if i == 0
                || h == 0
                || m > LIGHT_BRANCH * (total - m)
                || turns.get(h).is_some_and(|&j| j > LIGHT_BRANCH * turns.first().copied().unwrap_or(0.0))
            {
                WHOLE
            } else {
                h
            }
        })
        .collect()
}

/// What the root and each branch of a tree whose root turns on the world resist turning with, kg m²: the root about its own
/// joint, a branch about the joint it hangs on. Nothing for any other tree.
///
/// An arm of 1.5 kg and 0.8 m on a crank of 7.6 kg and 0.14 m is light by its mass, and it is the crank that goes where the
/// arm lets it: solved apart, the crank's stop and the arm's undid each other's answer in every pass (decisions §1350).
fn hinged(tree: &Tree, head: &[usize]) -> Vec<f64> {
    let turning = |l: &Link| {
        matches!(l.parent, Parent::World(_))
            && !matches!(l.joint.as_ref().map(|j| &j.1.kind), Some(JointKind::Slider { .. }))
    };
    if !tree.links.first().is_some_and(turning) {
        return Vec::new();
    }
    let mut out = vec![0.0; tree.links.len()];
    for (i, l) in tree.links.iter().enumerate() {
        let h = head.get(i).copied().unwrap_or(0);
        let joint = |k: &Link| k.joint.as_ref().map(|(_, d)| k.pose.transform_point(d.anchor_child));
        let about = tree.links.get(h).and_then(joint).unwrap_or(l.pose.position);
        let own = kn_math::det::max(l.inertia.x, kn_math::det::max(l.inertia.y, l.inertia.z));
        if let Some(slot) = out.get_mut(h) {
            *slot += own + l.mass * (l.pose.position - about).length_squared();
        }
    }
    out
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
    /// Tree `tree`'s links' branch keys.
    fn keys_of<'k>(&self, tree: usize, cache: &'k mut Branches) -> &'k [usize] {
        let find = || self.trees.get(tree).map_or_else(Vec::new, branch_keys);
        let Some(slot) = self.trees.slot(tree) else { return cache.others.entry(tree).or_insert_with(find) };
        if cache.own.len() <= slot {
            cache.own.resize_with(self.trees.len().max(slot + 1), || None);
        }
        cache.own.get_mut(slot).map_or(&[], |at| at.get_or_insert_with(find))
    }

    /// A link's branch key: its branch's head, or [`WHOLE`] (always when `split` is off).
    fn branch_of(&self, tree: usize, link: usize, split: bool, cache: &mut Branches) -> usize {
        if !split {
            return WHOLE;
        }
        self.keys_of(tree, cache).get(link).copied().unwrap_or(WHOLE)
    }

    /// `(ω h)²` of a row's spring on what it moves, 0 for any other row: one block's leftover speed `δ` on another branch's
    /// spring moves it `h δ` in the projection, and leaves that many times that speed's energy in it.
    fn beats(&self, row: &Row) -> f64 {
        let Kind::External { kind: ExternalKind::Compliant { stiffness, .. }, .. } = row.kind else { return 0.0 };
        self.h * self.h * stiffness * self.own_response(row)
    }

    /// Whether `tree` hangs from the world by a joint.
    fn tree_hangs(&self, tree: usize) -> bool {
        self.trees.get(tree).and_then(|t| t.links.first()).is_some_and(|l| matches!(l.parent, Parent::World(_)))
    }

    /// Whether a block has a spring too stiff for the substep to follow among its rows ([`super::Block::has_stiff`]) and stands
    /// on nothing but trees that hang from the world.
    ///
    /// What no joint holds to the world, a vehicle or a person, is solved as it was: a person's hands and feet hold with such
    /// springs, and with the longer solve people who scrambled up a slope came over its top no more (decisions §1227).
    pub(crate) fn hangs_stiff(&self, rows: &[Row], block: &super::Block) -> bool {
        let mut on = block.stands(rows).flat_map(|r| crate::rows::row_trees(r).into_iter().flatten());
        block.has_stiff(rows, self.h) && on.all(|t| self.tree_hangs(t))
    }

    /// The branches a row of `rows` pushes on from outside their tree ([`from_outside`]), and those of a tree that a
    /// stiff spring stands on ([`TOGETHER`]), which stay in their trees' whole blocks.
    pub(super) fn loaded_branches<'r>(
        &self,
        rows: impl Iterator<Item = &'r Row>,
        split: bool,
        cache: &mut Branches,
    ) -> BTreeSet<Key> {
        let mut out = BTreeSet::new();
        if !split {
            return out;
        }
        for row in rows {
            // Told only where there is a branch to keep in its tree's whole block: a wheel or a shaft that is a tree of its own
            // has none (decisions §1445).
            let mut branched = |t: usize| self.keys_of(t, cache).iter().any(|&k| k != WHOLE);
            let beats = if crate::rows::row_trees(row).into_iter().flatten().any(&mut branched) {
                self.beats(row)
            } else {
                0.0
            };
            if beats > TOGETHER {
                let on = crate::rows::row_trees(row).into_iter().flatten();
                for tree in on.filter(|&t| beats > STIFF || self.tree_hangs(t)) {
                    let keys = self.keys_of(tree, cache);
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
    pub(super) fn row_keys<'k>(
        &'k self,
        row: &'k Row,
        split: bool,
        loaded: &'k BTreeSet<Key>,
        cache: &'k mut Branches,
    ) -> impl Iterator<Item = Key> + 'k {
        let rope = match row.owner {
            Owner::Rope { rope, .. } => Some((WHOLE, rope)),
            _ => None,
        };
        let sides = row.sides.iter().filter_map(move |s| {
            let (Side::Body { tree, link, .. } | Side::Dof { tree, link, .. }) = *s else { return None };
            let branch = self.branch_of(tree, link, split, cache);
            Some((tree, if loaded.contains(&(tree, branch)) { WHOLE } else { branch }))
        });
        sides.chain(rope)
    }
}
