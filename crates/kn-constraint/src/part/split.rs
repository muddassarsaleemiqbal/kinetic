//! A step's islands, and a pass run over them on the thread pool.

use kn_articulation::{JointPlace, Tree};
use kn_body::Place;

use super::trees::{NO_PART, Part, Trees};
use crate::Scene;
use crate::block::Block;
use crate::rows::Row;
use crate::view::View;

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
    /// External rows.
    pub(crate) externals: Vec<usize>,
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
    /// Whether an external row says of itself what the world must know before the substep is over: one along a line, whose way it
    /// keeps, or a tread's, which slides with its partner's.
    pub(crate) told: bool,
    /// Each part's trees that answer with their springs this substep.
    pub(crate) sprung: Vec<Vec<crate::springs::Sprung>>,
    /// The trees' sets (kept for its storage).
    root: kn_math::UnionFind,
}

impl Islands {
    /// The work the last step had on jointed trees outside the island with the most of it, in contact rows: what other
    /// threads can take from the one with that island. A person standing on the ground brings some 120, and each costs
    /// tens of times a joint's row (every sweep walks its tree). The rows of joints and of what drives them are solved
    /// together, so theirs grows with their number's square: a car's 25 come to 10, a machine's 120 with its drive line
    /// and its tracks to 225 (decisions §1444). None before the first step, and after a restore.
    pub(crate) fn work_apart(&self) -> usize {
        let each = || {
            self.rows.iter().map(|rows| {
                let contacts = rows.iter().filter(|r| matches!(r.owner, crate::rows::Owner::Contact { .. })).count();
                let joints = rows.len() - contacts;
                contacts + joints * joints / TOGETHER
            })
        };
        each().sum::<usize>() - each().max().unwrap_or(0)
    }

    /// How many of each part's trees are such as `which` says.
    pub(crate) fn count(&self, which: impl Fn(usize) -> bool) -> Vec<usize> {
        let mut counts = vec![0; self.rows.len()];
        for (t, &(part, _)) in self.place.iter().enumerate() {
            if let Some(c) = usize::try_from(part).ok().and_then(|p| counts.get_mut(p)).filter(|_| which(t)) {
                *c += 1;
            }
        }
        counts
    }
}

/// The joint rows of an island each of which costs what a contact row does (an estimate, from scene T6-engines').
const TOGETHER: usize = 64;

impl Scene<'_> {
    /// The awake tree a body is a link of, if any.
    fn awake_tree(&self, body: usize) -> Option<u32> {
        match self.bodies.get(body)?.place {
            Place::Link { tree, .. } if self.trees.get(tree).is_some_and(|t| !t.asleep) => u32::try_from(tree).ok(),
            _ => None,
        }
    }

    /// The awake trees (each tree's flag in `awake`) a member's rows can touch, gathered into `out`.
    fn member_trees(&self, member: Member, awake: &[bool], out: &mut Vec<u32>) {
        out.clear();
        let wakes = |t: u32| usize::try_from(t).ok().and_then(|t| awake.get(t)).copied().unwrap_or(false);
        match member {
            Member::Joints(.., tree) => out.extend(Some(tree).filter(|&t| wakes(t))),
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
            Member::Externals(ei, _) => {
                out.extend(self.lone.roster.sides.get(ei).into_iter().flatten().copied().filter(|&t| wakes(t)));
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
        let roster = &self.lone.roster;
        let mut from = 0;
        for run in roster.in_trees.chunk_by(|a, b| a.1 == b.1) {
            out.extend(run.first().map(|&(_, tree)| Member::Joints(from, from + run.len(), tree)));
            from += run.len();
        }
        out.extend(roster.loops.iter().copied().map(Member::Loop));
        out.extend((0..self.couplings.len()).map(Member::Coupling));
        out.extend(self.lone.general_ropes.iter().copied().map(Member::Rope));
        from = 0;
        for run in roster.sides.chunk_by(|a, b| a == b) {
            out.push(Member::Externals(from, from + run.len()));
            from += run.len();
        }
        out.extend(self.lone.general.iter().map(|&pi| Member::Pair(pi)));
        out
    }

    /// Finds the step's islands (`Islands`): the awake trees joined through every member's rows, each island's
    /// trees numbered in world order and the islands by their first tree.
    pub(crate) fn find_islands(&mut self) {
        let mut islands = core::mem::take(&mut self.lone.islands);
        let n = self.trees.len();
        if u32::try_from(n).is_err() {
            return;
        }
        islands.root.reset(n);
        let members = self.members();
        let awake: Vec<bool> = self.trees.iter().map(|t| !t.asleep).collect();
        let mut touched = vec![false; n];
        let mut buf = Vec::new();
        // The first of the trees each member touches, which says its part.
        let mut firsts: Vec<u32> = Vec::with_capacity(members.len());
        for &m in &members {
            self.member_trees(m, &awake, &mut buf);
            firsts.push(buf.first().copied().unwrap_or(u32::MAX));
            for &t in &buf {
                if let Some(slot) = usize::try_from(t).ok().and_then(|k| touched.get_mut(k)) {
                    *slot = true;
                }
            }
            if let Some((&first, rest)) = buf.split_first() {
                let index = |t: u32| usize::try_from(t).unwrap_or(usize::MAX);
                for &t in rest {
                    islands.root.join(index(first), index(t));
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
            let Some(p) = part_of_root.get_mut(islands.root.find(t)) else { continue };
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
            m.externals.clear();
            m.pairs.clear();
            m.trees = usize::try_from(c).unwrap_or(0);
        }
        for (&m, &first) in members.iter().zip(&firsts) {
            let part = usize::try_from(first)
                .ok()
                .and_then(|t| islands.place.get(t))
                .and_then(|&(p, _)| usize::try_from(p).ok())
                .unwrap_or(still);
            let Some(list) = islands.parts.get_mut(part) else { continue };
            match m {
                Member::Joints(from, to, _) if part != still => {
                    let run = self.lone.roster.in_trees.get(from..to).unwrap_or(&[]);
                    list.joints.extend(run.iter().map(|&(ji, _)| ji));
                }
                Member::Joints(..) => {}
                Member::Loop(ji) => list.loops.push(ji),
                Member::Coupling(ci) => list.couplings.push(ci),
                Member::Rope(ri) => list.ropes.push(ri),
                Member::Externals(from, to) => list.externals.extend(from..to),
                Member::Pair(pi) => list.pairs.push(pi),
            }
        }
        islands.told = self.lone.roster.told;
        islands.rows.truncate(still + 1);
        islands.rows.resize_with(still + 1, Vec::new);
        islands.blocks.truncate(still + 1);
        islands.blocks.resize_with(still + 1, Vec::new);
        islands.sprung.truncate(still + 1);
        islands.sprung.resize_with(still + 1, Vec::new);
        self.lone.islands = islands;
    }

    /// Runs `f` on every island's part, its rows and its blocks, on the thread pool. Each part gets its own trees
    /// mutably and every tree of no island shared; what any part reads of another's trees is nothing, so the result
    /// does not depend on the number of threads.
    pub(crate) fn run_parts<F, R>(&mut self, islands: &mut Islands, f: F) -> Vec<R>
    where
        F: Fn(&mut Part<'_>, &mut Vec<Row>, &mut Vec<Block>) -> R + Sync + Send,
        R: Send,
    {
        let h = crate::view::View::substep(self);
        let lone = &*self.lone;
        let shared_trees: Vec<usize> = lone.shared.iter().filter_map(|&i| lone.trees.get(i).copied()).collect();
        let is_general = &lone.is_general;
        let mut mine: Vec<Vec<(usize, &mut Tree)>> =
            islands.parts.iter().map(|m| Vec::with_capacity(m.trees)).collect();
        let mut others: Vec<Option<&Tree>> = Vec::with_capacity(self.trees.len());
        let contact_hertz = self.contact_hertz();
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
        let (ropes, externals) = (&*self.ropes, &*self.externals);
        let (branches, contact_sweeps) = (self.settings.branch_blocks, self.settings.contact_sweeps);
        let (place, others, shared_trees) = (&islands.place, &others, &shared_trees);
        let parts: Vec<Part<'_>> = mine
            .into_iter()
            .enumerate()
            .map(|(p, mine)| Part {
                h,
                contact_hertz,
                bodies,
                statics,
                joints,
                couplings,
                externals,
                ropes,
                branches,
                contact_sweeps,
                lone,
                is_general,
                shared_trees,
                trees: Trees { place, me: u32::try_from(p).unwrap_or(NO_PART), mine, others },
                chain: crate::solve::Chain::default(),
                sprung: Vec::new(),
                rubs: Vec::new(),
            })
            .collect();
        let kept = islands.rows.iter_mut().zip(&mut islands.blocks).zip(&mut islands.sprung);
        crate::home::at_home(parts.into_iter().zip(kept), |(mut part, ((rows, blocks), sprung))| {
            part.sprung = core::mem::take(sprung);
            let out = f(&mut part, rows, blocks);
            *sprung = core::mem::take(&mut part.sprung);
            out
        })
    }
}

/// One member of the general solver, or a run of them on the same trees: a person's fifteen joints and thirty-seven muscles are one
/// look each.
#[derive(Clone, Copy, Debug)]
enum Member {
    /// The joints from one place in [`Roster::in_trees`](crate::roster::Roster) to another, and their tree.
    Joints(usize, usize, u32),
    Loop(usize),
    Coupling(usize),
    Rope(usize),
    /// The external rows from one to another.
    Externals(usize, usize),
    Pair(usize),
}
