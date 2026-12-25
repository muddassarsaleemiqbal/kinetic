//! What a step asks of every joint and every external row, asked once.
//!
//! A joint's entry is some 800 bytes and an external row's 440, and a step went through all of them one after another two dozen
//! times on one thread, to find the loops among them, the driven ones, or which trees they are on: a hundred people's 1,500
//! joints and 3,700 muscle rows, brought back each time from the core that last wrote them. They are looked through once now, side
//! by side, as the step begins, and what was found is read from there (decisions §1376). None of it changes before the step's
//! end: a joint breaks after the last substep, and every change from outside comes between steps.
//!
//! Most steps change none of it, so it stands from step to step until the world's structure is edited or a row or a drive
//! becomes another kind of thing ([`Roster::other_sort`], [`Roster::other_drive`]): a muscle row set anew each step to a new position is
//! a spring still (decisions §1380). A debug build looks through them all the same, and compares.

use rayon::prelude::*;

use kn_articulation::{ExternalEntry, ExternalKind, ExternalSide, JointEntry, JointPlace};
use kn_body::{BodyEntry, Place};

use crate::Scene;

/// Entries a task looks through, at least.
const ENTRIES: usize = 512;

/// The least springs on a tree for it to answer with them (`solve/sprung.rs`), and to be held up by them.
pub(crate) const SPRUNG: usize = 6;

/// No tree: a side on nothing that moves, or no side.
pub(crate) const NO_TREE: u32 = u32::MAX;

/// What a step's joints and external rows are, by their indices (module documentation).
#[derive(Clone, Debug, Default)]
pub struct Roster {
    /// Whether it stands for the step under way.
    pub called: bool,
    /// The world's structure it was called at, while it still tells the truth.
    at: Option<u64>,
    /// The loop joints.
    pub loops: Vec<usize>,
    /// The joints in trees with a drive or a drive's damping.
    pub driven: Vec<usize>,
    /// The joints in trees, each with its tree.
    pub(crate) in_trees: Vec<(usize, u32)>,
    /// Each external row's sides' trees, in their order, or [`NO_TREE`].
    pub(crate) sides: Vec<[u32; 3]>,
    /// The bodies the external rows act on, in the rows' order.
    pub on_bodies: Vec<usize>,
    /// The external rows that keep their sides moving at a rate.
    pub rated: Vec<usize>,
    /// The trees that springs on their own joints hold up, a person's muscles, in order (`solve/sprung.rs`); while it is called, the
    /// tree of each such spring.
    pub(crate) sprung: Vec<u32>,
    /// Whether an external row is a spring.
    pub(crate) soft: bool,
    /// Whether an external row says of itself what the world must know before the substep is over: one along a line, whose way it
    /// keeps, or a tread's, which slides with its partner's.
    pub(crate) told: bool,
    /// Whether the world knows that no body rides on another's link (`composite.rs` in `kn-articulation`): none then has forces of
    /// its own to hold.
    pub unridden: bool,
}

/// Whether a row of `kind` keeps its sides moving at a rate.
fn holds_rate(kind: ExternalKind) -> bool {
    match kind {
        ExternalKind::Bounded { rate, .. } | ExternalKind::OneWay { rate } | ExternalKind::Resist { rate, .. } => {
            rate != 0.0
        }
        _ => false,
    }
}

/// The trees of external row `e`'s sides, in their order.
fn trees_of(e: &ExternalEntry, bodies: &[BodyEntry], joints: &[JointEntry]) -> [u32; 3] {
    let mut out = [NO_TREE; 3];
    for (slot, side) in out.iter_mut().zip(e.sides.iter().flatten()) {
        let tree = match *side {
            ExternalSide::Body { body, .. } => match bodies.get(body).map(|b| b.place) {
                Some(Place::Link { tree, .. }) => Some(tree),
                _ => None,
            },
            ExternalSide::Dof { joint, .. } => match joints.get(joint).map(|j| j.place) {
                Some(JointPlace::Tree { tree, .. }) => Some(tree),
                _ => None,
            },
        };
        *slot = tree.and_then(|t| u32::try_from(t).ok()).unwrap_or(NO_TREE);
    }
    out
}

/// The part of a roster one task finds.
type Found = Roster;

impl Roster {
    /// Takes in what the task after its own found.
    fn take(&mut self, next: &mut Found) {
        self.loops.append(&mut next.loops);
        self.driven.append(&mut next.driven);
        self.in_trees.append(&mut next.in_trees);
        self.sides.append(&mut next.sides);
        self.on_bodies.append(&mut next.on_bodies);
        self.rated.append(&mut next.rated);
        self.sprung.append(&mut next.sprung);
        self.soft |= next.soft;
        self.told |= next.told;
    }

    /// Notes joint `ji`, `j`.
    fn joint(&mut self, ji: usize, j: &JointEntry) {
        match j.place {
            JointPlace::Loop => self.loops.push(ji),
            JointPlace::Tree { tree, .. } => {
                self.in_trees.push((ji, u32::try_from(tree).unwrap_or(NO_TREE)));
                if j.drive != 0.0 || j.drive_damping != 0.0 {
                    self.driven.push(ji);
                }
            }
            _ => {}
        }
    }

    /// Notes external row `ei`, `e`, whose sides are on `trees`.
    fn external(&mut self, ei: usize, e: &ExternalEntry, trees: [u32; 3]) {
        self.sides.push(trees);
        if let ([Some(ExternalSide::Dof { .. }), None, None], ExternalKind::Compliant { .. }) = (e.sides, e.kind) {
            self.sprung.extend(trees.first().copied().filter(|&t| t != NO_TREE));
        }
        self.on_bodies.extend(e.sides.iter().flatten().filter_map(|s| match *s {
            ExternalSide::Body { body, .. } => Some(body),
            ExternalSide::Dof { .. } => None,
        }));
        if holds_rate(e.kind) {
            self.rated.push(ei);
        }
        self.soft |= matches!(e.kind, ExternalKind::Compliant { .. });
        self.told |= e.line.is_some() || matches!(e.kind, ExternalKind::Series { .. });
    }

    /// The trees that the external rows join, in pairs: a row's first with each of its others. What they join moves together, the three
    /// shafts of an epicyclic gear too.
    pub fn across(&self) -> impl Iterator<Item = [usize; 2]> {
        self.sides.iter().flat_map(|sides| {
            let mut trees = sides.iter().filter(|&&t| t != NO_TREE).map(|&t| usize::try_from(t).unwrap_or(usize::MAX));
            let first = trees.next();
            trees.filter_map(move |other| first.map(|first| [first, other]))
        })
    }

    /// Looks through `joints` and `externals`, which stand on `bodies`.
    pub fn call(&mut self, joints: &[JointEntry], externals: &[ExternalEntry], bodies: &[BodyEntry]) {
        let of_joints = |(c, chunk): (usize, &[JointEntry])| {
            let mut found = Found::default();
            chunk.iter().enumerate().for_each(|(k, j)| found.joint(c * ENTRIES + k, j));
            found
        };
        let of_rows = |(c, chunk): (usize, &[ExternalEntry])| {
            let mut found = Found::default();
            for (k, e) in chunk.iter().enumerate() {
                found.external(c * ENTRIES + k, e, trees_of(e, bodies, joints));
            }
            found
        };
        let mut found: Vec<Found> = if joints.len().max(externals.len()) <= ENTRIES {
            vec![of_joints((0, joints)), of_rows((0, externals))]
        } else {
            let joints = joints.par_chunks(ENTRIES).enumerate().map(of_joints);
            joints.chain(externals.par_chunks(ENTRIES).enumerate().map(of_rows)).collect()
        };
        self.clear();
        found.iter_mut().for_each(|f| self.take(f));
        self.sprung.sort_unstable();
        self.sprung = self
            .sprung
            .chunk_by(|a, b| a == b)
            .filter(|of| of.len() >= SPRUNG)
            .filter_map(|of| of.first())
            .copied()
            .collect();
        self.called = true;
    }

    /// Takes the roster of a world of this `structure` for the step under way: the last one, if it still stands.
    pub fn keep_or_call(
        &mut self,
        structure: u64,
        joints: &[JointEntry],
        externals: &[ExternalEntry],
        bodies: &[BodyEntry],
    ) {
        if self.at == Some(structure) {
            self.called = true;
            debug_assert!(self.agrees(joints, externals, bodies), "a kept roster is not the step's");
        } else {
            self.call(joints, externals, bodies);
            self.at = Some(structure);
        }
    }

    /// Whether it stands for the step under way in a world of this `structure`.
    #[must_use]
    pub fn stands(&self, structure: u64) -> bool {
        self.called && self.at == Some(structure)
    }

    /// Whether looking through them all again finds the same.
    fn agrees(&self, joints: &[JointEntry], externals: &[ExternalEntry], bodies: &[BodyEntry]) -> bool {
        let mut fresh = Self::default();
        fresh.call(joints, externals, bodies);
        self.loops == fresh.loops
            && self.driven == fresh.driven
            && self.in_trees == fresh.in_trees
            && self.sides == fresh.sides
            && self.on_bodies == fresh.on_bodies
            && self.rated == fresh.rated
            && self.sprung == fresh.sprung
            && (self.soft, self.told) == (fresh.soft, fresh.told)
    }

    /// No longer trusted: the next step looks through them all.
    pub const fn forget(&mut self) {
        (self.called, self.at) = (false, None);
    }

    /// The step it was called for is over. It stands for the next one still, if nothing changes.
    pub const fn over(&mut self) {
        self.called = false;
    }

    /// A row or a drive became another kind of thing: the next step looks through them all, this one's stands.
    pub const fn other(&mut self) {
        self.at = None;
    }

    /// Whether an external row of kind `is` is another sort of row than one of kind `was`.
    #[must_use]
    pub fn other_sort(was: ExternalKind, is: ExternalKind) -> bool {
        let sort = |k: ExternalKind| {
            (holds_rate(k), matches!(k, ExternalKind::Compliant { .. }), matches!(k, ExternalKind::Series { .. }))
        };
        sort(was) != sort(is)
    }

    /// Whether a joint whose drive and its damping were `was` and now are `is` is driven now and was not, or the other way round.
    #[must_use]
    pub fn other_drive(was: (f64, f64), is: (f64, f64)) -> bool {
        let any = |(effort, damping): (f64, f64)| effort != 0.0 || damping != 0.0;
        any(was) != any(is)
    }

    /// Forgets the step.
    fn clear(&mut self) {
        self.loops.clear();
        self.driven.clear();
        self.in_trees.clear();
        self.sides.clear();
        self.on_bodies.clear();
        self.rated.clear();
        self.sprung.clear();
        (self.called, self.at, self.soft, self.told) = (false, None, false, false);
    }
}

impl Scene<'_> {
    /// Calls the step's roster if none stands: a world does as its step begins.
    pub fn call_roster(&mut self) {
        if !self.lone.roster.called {
            let Self { lone, joints, externals, bodies, .. } = self;
            lone.roster.call(joints, externals, bodies);
        }
    }

    /// The step's driven joints ([`Roster::driven`]).
    pub(crate) fn driven_joints(&self) -> impl Iterator<Item = &JointEntry> {
        self.lone.roster.driven.iter().filter_map(|&ji| self.joints.get(ji))
    }

    /// Each driven joint's drive and its damping, by its tree and link.
    pub(crate) fn drives(&self) -> std::collections::BTreeMap<(usize, usize), (f64, f64)> {
        kn_articulation::drives(self.driven_joints())
    }

    /// The step's loop joints ([`Roster::loops`]).
    pub(crate) fn loop_joints(&self) -> impl Iterator<Item = &JointEntry> + Clone {
        self.lone.roster.loops.iter().filter_map(|&ji| self.joints.get(ji)).filter(|j| j.place == JointPlace::Loop)
    }
}
