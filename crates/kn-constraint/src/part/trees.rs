//! One island's view of a world for a pass: its trees borrowed mutably, the rest of what its rows read shared.

use kn_articulation::{CouplingEntry, ExternalEntry, JointEntry, Tree};
use kn_body::{BodyEntry, Pose};

use crate::lone::Lone;
use crate::view::View;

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
