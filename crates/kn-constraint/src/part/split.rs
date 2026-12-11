//! A step's islands, and a pass run over them on the thread pool.

use rayon::prelude::*;

use kn_articulation::{JointPlace, Tree};
use kn_body::Place;

use super::trees::{NO_PART, Part, Trees};
use crate::Scene;
use crate::block::Block;
use crate::rows::Row;

/// What one island's rows are built from, each in the order the serial build takes them.
#[derive(Clone, Debug, Default)]
pub(crate) struct Members {
    /// Tree joints with limit or friction rows.
    pub(crate) joints: Vec<usize>,
    /// Loop joints.
    pub(crate) loops: Vec<usize>,
    /// Ratio couplings.
    pub(crate) couplings: Vec<usize>,
    /// Ropes.
    pub(crate) ropes: Vec<usize>,
    /// Touching pairs left to the general solver, by index in the contact set.
    pub(crate) pairs: Vec<usize>,
    /// The number of trees in the island.
    pub(crate) trees: usize,
}

/// The general solver's islands for a step: sets of awake trees that no joint, coupling or contact joins to
/// another. The last part holds whatever touches no awake tree (a loop joint between two sleeping bodies), whose
/// rows only keep their impulses.
#[derive(Clone, Debug, Default)]
pub(crate) struct Islands {
    /// Each tree's part and its slot among that part's trees (in world order), or [`NO_PART`].
    pub(crate) place: Vec<(u32, u32)>,
    /// Each part's members.
    pub(crate) parts: Vec<Members>,
    /// Each part's rows for the substep, as last built.
    pub(crate) rows: Vec<Vec<Row>>,
    /// Each part's joint blocks for the substep.
    pub(crate) blocks: Vec<Vec<Block>>,
    /// Union-find parents, by tree (kept for its storage).
    root: Vec<u32>,
}

/// The root of `i` in the union-find `root`, halving the path as it goes.
fn find(root: &mut [u32], mut i: u32) -> u32 {
    loop {
        let Some(p) = usize::try_from(i).ok().and_then(|k| root.get(k)).copied() else { return i };
        if p == i {
            return i;
        }
        let gp = usize::try_from(p).ok().and_then(|k| root.get(k)).copied().unwrap_or(p);
        if let Some(slot) = usize::try_from(i).ok().and_then(|k| root.get_mut(k)) {
            *slot = gp;
        }
        i = gp;
    }
}

/// Joins `a` and `b` in the union-find `root`, under the lower root.
fn union(root: &mut [u32], a: u32, b: u32) {
    let (ra, rb) = (find(root, a), find(root, b));
    let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
    if let Some(slot) = usize::try_from(hi).ok().and_then(|k| root.get_mut(k)) {
        *slot = lo;
    }
}

impl Scene<'_> {
    /// The awake tree a body is a link of, if any.
    fn awake_tree(&self, body: usize) -> Option<u32> {
        match self.bodies.get(body)?.place {
            Place::Link { tree, .. } if self.trees.get(tree).is_some_and(|t| !t.asleep) => u32::try_from(tree).ok(),
            _ => None,
        }
    }

    /// The awake trees a member's rows can touch, gathered into `out`.
    fn member_trees(&self, member: Member, out: &mut Vec<u32>) {
        out.clear();
        match member {
            Member::Joint(ji) => {
                if let Some(JointPlace::Tree { tree, .. }) = self.joints.get(ji).map(|j| j.place)
                    && self.trees.get(tree).is_some_and(|t| !t.asleep)
                    && let Ok(t) = u32::try_from(tree)
                {
                    out.push(t);
                }
            }
            Member::Loop(ji) => {
                if let Some(j) = self.joints.get(ji) {
                    out.extend(self.awake_tree(j.parent));
                    out.extend(self.awake_tree(j.child));
                }
            }
            Member::Coupling(ci) => {
                for &(joint, _) in self.couplings.get(ci).map_or(&[][..], |c| c.terms.as_slice()) {
                    if let Some(JointPlace::Tree { tree, .. }) = self.joints.get(joint).map(|j| j.place)
                        && self.trees.get(tree).is_some_and(|t| !t.asleep)
                        && let Ok(t) = u32::try_from(tree)
                    {
                        out.push(t);
                    }
                }
            }
            Member::Rope(ri) => {
                for n in self.ropes.get(ri).map_or(&[][..], |r| r.nodes.as_slice()) {
                    out.extend(self.awake_tree(n.body));
                }
            }
            Member::Pair(pi) => {
                if let Some(p) = self.contacts.pairs().get(pi) {
                    out.extend(self.awake_tree(p.a));
                    out.extend(self.awake_tree(p.b));
                }
            }
        }
    }

    /// Every member of the general solver, in the order the serial build takes them.
    fn members(&self) -> Vec<Member> {
        let mut out = Vec::new();
        for (ji, j) in self.joints.iter().enumerate() {
            if matches!(j.place, JointPlace::Tree { .. }) {
                out.push(Member::Joint(ji));
            }
        }
        for (ji, j) in self.joints.iter().enumerate() {
            if j.place == JointPlace::Loop {
                out.push(Member::Loop(ji));
            }
        }
        out.extend((0..self.couplings.len()).map(Member::Coupling));
        out.extend((0..self.ropes.len()).map(Member::Rope));
        out.extend(self.lone.general.iter().map(|&pi| Member::Pair(pi)));
        out
    }

    /// Finds the step's islands (`Islands`): the awake trees joined through every member's rows, each island's
    /// trees numbered in world order and the islands by their first tree.
    pub(crate) fn find_islands(&mut self) {
        let mut islands = core::mem::take(&mut self.lone.islands);
        let n = self.trees.len();
        let Ok(n32) = u32::try_from(n) else { return };
        islands.root.clear();
        islands.root.extend(0..n32);
        let members = self.members();
        let mut touched = vec![false; n];
        let mut buf = Vec::new();
        for &m in &members {
            self.member_trees(m, &mut buf);
            for &t in &buf {
                if let Some(slot) = usize::try_from(t).ok().and_then(|k| touched.get_mut(k)) {
                    *slot = true;
                }
            }
            if let Some((&first, rest)) = buf.split_first() {
                for &t in rest {
                    union(&mut islands.root, first, t);
                }
            }
        }
        // Each root's part, numbered by the island's first tree; each tree's slot in its part.
        let mut part_of_root = vec![NO_PART; n];
        islands.place.clear();
        islands.place.resize(n, (NO_PART, 0));
        let mut counts: Vec<u32> = Vec::new();
        for (t, &on) in touched.iter().enumerate() {
            if !on {
                continue;
            }
            let Ok(t32) = u32::try_from(t) else { continue };
            let r = find(&mut islands.root, t32);
            let Some(p) = usize::try_from(r).ok().and_then(|k| part_of_root.get_mut(k)) else { continue };
            if *p == NO_PART {
                *p = u32::try_from(counts.len()).unwrap_or(NO_PART);
                counts.push(0);
            }
            let part = *p;
            if let Some(c) = usize::try_from(part).ok().and_then(|k| counts.get_mut(k))
                && let Some(slot) = islands.place.get_mut(t)
            {
                *slot = (part, *c);
                *c += 1;
            }
        }
        // The parts' members, and a last part for the members on no awake tree.
        let still = counts.len();
        islands.parts.truncate(still + 1);
        islands.parts.resize_with(still + 1, Members::default);
        for (m, &c) in islands.parts.iter_mut().zip(counts.iter().chain([&0])) {
            m.joints.clear();
            m.loops.clear();
            m.couplings.clear();
            m.ropes.clear();
            m.pairs.clear();
            m.trees = usize::try_from(c).unwrap_or(0);
        }
        for &m in &members {
            self.member_trees(m, &mut buf);
            let part = buf
                .first()
                .and_then(|&t| islands.place.get(usize::try_from(t).ok()?))
                .and_then(|&(p, _)| usize::try_from(p).ok())
                .unwrap_or(still);
            let Some(list) = islands.parts.get_mut(part) else { continue };
            match m {
                Member::Joint(ji) if part != still => list.joints.push(ji),
                Member::Joint(_) => {}
                Member::Loop(ji) => list.loops.push(ji),
                Member::Coupling(ci) => list.couplings.push(ci),
                Member::Rope(ri) => list.ropes.push(ri),
                Member::Pair(pi) => list.pairs.push(pi),
            }
        }
        islands.rows.truncate(still + 1);
        islands.rows.resize_with(still + 1, Vec::new);
        islands.blocks.truncate(still + 1);
        islands.blocks.resize_with(still + 1, Vec::new);
        self.lone.islands = islands;
    }

    /// Runs `f` on every island's part, its rows and its blocks, on the thread pool. Each part gets its own trees
    /// mutably and every tree of no island shared; what any part reads of another's trees is nothing, so the result
    /// does not depend on the number of threads.
    pub(crate) fn run_parts<F>(&mut self, islands: &mut Islands, f: F)
    where
        F: Fn(&mut Part<'_>, &mut [Row], &mut Vec<Block>) + Sync + Send,
    {
        let h = crate::view::View::substep(self);
        let lone = &mut *self.lone;
        let shared_trees: Vec<usize> = lone.shared.iter().filter_map(|&i| lone.trees.get(i).copied()).collect();
        let general_trees = &lone.general_trees;
        let mut mine: Vec<Vec<(usize, &mut Tree)>> =
            islands.parts.iter().map(|m| Vec::with_capacity(m.trees)).collect();
        let mut others: Vec<Option<&Tree>> = Vec::with_capacity(self.trees.len());
        for (i, t) in self.trees.iter_mut().enumerate() {
            let part = islands
                .place
                .get(i)
                .filter(|p| p.0 != NO_PART)
                .and_then(|p| usize::try_from(p.0).ok())
                .and_then(|p| mine.get_mut(p));
            if let Some(list) = part {
                list.push((i, t));
                others.push(None);
            } else {
                others.push(Some(t));
            }
        }
        let (bodies, statics, joints, couplings) = (self.bodies, self.statics, &*self.joints, &*self.couplings);
        let ropes = &*self.ropes;
        let branches = self.settings.branch_blocks;
        let (place, others, shared_trees) = (&islands.place, &others, &shared_trees);
        let parts: Vec<Part<'_>> = mine
            .into_iter()
            .enumerate()
            .map(|(p, mine)| Part {
                h,
                bodies,
                statics,
                joints,
                couplings,
                ropes,
                branches,
                general_trees,
                shared_trees,
                trees: Trees { place, me: u32::try_from(p).unwrap_or(NO_PART), mine, others },
            })
            .collect();
        parts.into_par_iter().zip(islands.rows.par_iter_mut()).zip(islands.blocks.par_iter_mut()).for_each(
            |((mut part, rows), blocks)| {
                f(&mut part, rows, blocks);
            },
        );
    }
}

/// One member of the general solver.
#[derive(Clone, Copy, Debug)]
enum Member {
    Joint(usize),
    Loop(usize),
    Coupling(usize),
    Rope(usize),
    Pair(usize),
}
