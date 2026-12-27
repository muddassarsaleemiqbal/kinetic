//! One island's view of a world for a pass: its trees borrowed mutably, the rest of what its rows read shared.

use kn_articulation::{CouplingEntry, ExternalEntry, JointEntry, Tree};
use kn_body::{BodyEntry, Pose};
use rayon::prelude::*;

use crate::lone::Lone;
use crate::view::View;

/// From so many trees on, a part's are gone through side by side.
pub(crate) const SIDE_BY_SIDE: usize = 64;

/// No part: a tree no row of the substep touches, read shared by every part.
pub(crate) const NO_PART: u32 = u32::MAX;

/// One island's view of a world for a pass of the general solver.
pub(crate) struct Part<'p> {
    /// The substep length, in seconds.
    pub(crate) h: f64,
    /// The contacts' natural frequency in it, Hz.
    pub(crate) contact_hertz: f64,
    /// The bodies.
    pub(crate) bodies: &'p [BodyEntry],
    /// Static bodies' poses, by static index.
    pub(crate) statics: &'p [Pose],
    /// The joints.
    pub(crate) joints: &'p [JointEntry],
    /// The ratio couplings.
    pub(crate) couplings: &'p [CouplingEntry],
    /// The external rows' entries.
    pub(crate) externals: &'p [ExternalEntry],
    /// The ropes.
    pub(crate) ropes: &'p [kn_rope::Rope<usize>],
    /// Whether a tree's light branches have joint blocks of their own (`block/branch.rs`).
    pub(crate) branches: bool,
    /// The most sweeps a contact's rows take in a pass (`Settings::contact_sweeps`).
    pub(crate) contact_sweeps: usize,
    /// The packed solver, for the bodies it shares.
    pub(crate) lone: &'p Lone,
    /// Whether each tree is one of the awake ones the general solver integrates.
    pub(crate) is_general: &'p [bool],
    /// The trees of the packed bodies the general solver's rows also touch (`lone.rs`).
    pub(crate) shared_trees: &'p [usize],
    /// The island's trees.
    pub(crate) trees: Trees<'p>,
    /// The sweep's chain cursor (`solve/chain.rs`).
    pub(crate) chain: crate::solve::Chain,
    /// Its trees that answer with their springs this substep (`solve/sprung.rs`).
    pub(crate) sprung: Vec<crate::springs::Sprung>,
    /// The most each contact row may rub with, by its place among them, while friction is held to what it was (`solve/sprung.rs`);
    /// empty while it goes by the normals.
    pub(crate) rubs: Vec<f64>,
}

/// An island's trees: its own, borrowed mutably, by their slot, and every tree of no island, borrowed shared.
pub(crate) struct Trees<'p> {
    /// Each world tree's part and its slot in that part's `mine`, or [`NO_PART`].
    pub(super) place: &'p [(u32, u32)],
    /// This part's number.
    pub(super) me: u32,
    /// This part's trees, with their world index.
    pub(super) mine: Vec<(usize, &'p mut Tree)>,
    /// Each world tree of no part (a sleeping tree, a tree no row touches), else `None`.
    pub(super) others: &'p [Option<&'p Tree>],
}

#[cfg(test)]
impl<'p> Trees<'p> {
    /// A part of its own of `mine`, world tree `k` in slot `k` (tests).
    pub(crate) fn only(place: &'p [(u32, u32)], mine: Vec<(usize, &'p mut Tree)>) -> Self {
        Self { place, me: 0, mine, others: &[] }
    }
}

impl Trees<'_> {
    /// The slot of world tree `t` in this part, if it is this part's.
    pub(crate) fn slot(&self, t: usize) -> Option<usize> {
        let &(part, slot) = self.place.get(t)?;
        if part == self.me { usize::try_from(slot).ok() } else { None }
    }

    /// The number of this part's trees.
    pub(crate) fn len(&self) -> usize {
        self.mine.len()
    }

    /// World tree `t`: this part's, or one of no part.
    pub(crate) fn get(&self, t: usize) -> Option<&Tree> {
        match self.slot(t) {
            Some(s) => self.mine.get(s).map(|(_, tree)| &**tree),
            None => self.others.get(t).copied().flatten(),
        }
    }

    /// World tree `t`, if it is this part's.
    pub(crate) fn get_mut(&mut self, t: usize) -> Option<&mut Tree> {
        let s = self.slot(t)?;
        self.mine.get_mut(s).map(|(_, tree)| &mut **tree)
    }

    /// This part's trees, with their world index.
    pub(crate) fn mine_mut(&mut self) -> impl Iterator<Item = (usize, &mut Tree)> {
        self.mine.iter_mut().map(|(i, t)| (*i, &mut **t))
    }

    /// Does `each` to every one of this part's trees, given with its world index, and sums what they give: side by side where there are
    /// many, for an island may be a whole scene, 640 cylinders whose pumps sit on two shafts.
    pub(crate) fn each_mut(&mut self, each: impl Fn(usize, &mut Tree) -> u64 + Sync) -> u64 {
        if self.mine.len() < SIDE_BY_SIDE {
            return self.mine_mut().map(|(i, t)| each(i, t)).sum();
        }
        self.mine.par_iter_mut().with_min_len(SIDE_BY_SIDE / 4).map(|(i, t)| each(*i, t)).sum()
    }
}

impl View for Part<'_> {
    fn tree(&self, i: usize) -> Option<&Tree> {
        self.trees.get(i)
    }

    fn bodies(&self) -> &[BodyEntry] {
        self.bodies
    }

    fn statics(&self) -> &[Pose] {
        self.statics
    }

    fn joints(&self) -> &[JointEntry] {
        self.joints
    }

    fn couplings(&self) -> &[CouplingEntry] {
        self.couplings
    }

    fn externals(&self) -> &[ExternalEntry] {
        self.externals
    }

    fn is_general(&self) -> &[bool] {
        self.is_general
    }

    fn substep(&self) -> f64 {
        self.h
    }

    fn contact_hertz(&self) -> f64 {
        self.contact_hertz
    }
}
