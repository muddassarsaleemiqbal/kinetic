//! The places removed things leave, used again (`docs/decisions.md`): a body, a joint or an external row taken out of
//! the world gives its index back, and the next one made takes it, so a world that people and debris come and go in
//! for hours stays the size of what stands in it.
//!
//! - **An id names one thing, ever.** An id is an index and its place's generation, which moves on when the place is
//!   given back; an id of an earlier generation names nothing ([`World::at`] and its fellows give it an index past
//!   every list's end), so whoever still holds the id of a thing removed reads and moves no other.
//! - **Nothing of the last holder is left.** Taking a body out takes with it all that is kept by its index: its
//!   joints and external rows, its group, layers, payload, added inertia, damping, load, and every pair it was in.
//! - **A world nothing was removed from is numbered as it always was,** in the order things were made. The emptied
//!   trees that joining bodies leaves are given back only once something has been removed.

use kn_articulation::{ExternalEntry, ExternalKind, ExternalSide, JointPlace, Tree};
use kn_body::{Place, Pose};

use super::{BodyId, ExternalRowId, JointId, World};

/// One list's places: each one's generation, and the free ones.
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Places {
    /// By place, how many things it has held before; shorter than the list when the last ones have held none.
    generations: Vec<u32>,
    /// The free places, the last freed taken first.
    free: Vec<usize>,
}

impl Places {
    /// The generation place `i` is at.
    pub(crate) fn generation(&self, i: usize) -> u32 {
        self.generations.get(i).copied().unwrap_or(0)
    }

    /// Gives place `i` back.
    fn free(&mut self, i: usize) {
        if self.generations.len() <= i {
            self.generations.resize(i + 1, 0);
        }
        // A place that has held four billion things is not used again.
        if let Some(g) = self.generations.get_mut(i)
            && let Some(next) = g.checked_add(1)
        {
            *g = next;
            self.free.push(i);
        }
    }

    /// Puts `x` in the last freed place of `list`, or at its end; returns where, and whether the place was used
    /// before.
    fn put<T>(&mut self, list: &mut Vec<T>, x: T) -> (usize, bool) {
        if let Some(i) = self.free.pop()
            && let Some(slot) = list.get_mut(i)
        {
            *slot = x;
            return (i, true);
        }
        super::grow::push(list, x);
        (list.len() - 1, false)
    }

    /// Where [`Places::put`] would put the next into a list of `len`.
    fn next(&self, len: usize) -> usize {
        self.free.last().copied().unwrap_or(len)
    }

    /// Takes in another world's places, its list following one of `len` (`absorb.rs`), by where each goes.
    fn absorb(&mut self, other: &Self, at: impl Fn(usize) -> Option<usize>) {
        for (i, &g) in other.generations.iter().enumerate() {
            let Some(to) = at(i).filter(|_| g > 0) else { continue };
            if self.generations.len() <= to {
                self.generations.resize(to + 1, 0);
            }
            if let Some(slot) = self.generations.get_mut(to) {
                *slot = g;
            }
        }
        self.free.extend(other.free.iter().filter_map(|&i| at(i)));
    }
}

/// The world's places.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Slots {
    pub(crate) bodies: Places,
    pub(crate) joints: Places,
    pub(crate) externals: Places,
    /// The statics' and the trees' free places: nothing outside names them, so they need no generation.
    statics: Vec<usize>,
    trees: Vec<usize>,
    /// Whether anything has ever been removed.
    used: bool,
}

impl World {
    /// Body `id`'s index, past every list's end for one no longer (or never) in this world.
    pub(crate) fn at(&self, id: BodyId) -> usize {
        if self.slots.bodies.generation(id.0) == id.1 { id.0 } else { usize::MAX }
    }

    /// Joint `id`'s index, as [`World::at`].
    pub(crate) fn joint_at(&self, id: JointId) -> usize {
        if self.slots.joints.generation(id.0) == id.1 { id.0 } else { usize::MAX }
    }

    /// External row `id`'s index, as [`World::at`].
    pub(crate) fn row_at(&self, id: ExternalRowId) -> usize {
        if self.slots.externals.generation(id.0) == id.1 { id.0 } else { usize::MAX }
    }

    /// The id of the body at index `i` now.
    pub(crate) fn body_id(&self, i: usize) -> BodyId {
        BodyId(i, self.slots.bodies.generation(i))
    }

    /// The id of the joint at index `i` now.
    pub(crate) fn joint_id(&self, i: usize) -> JointId {
        JointId(i, self.slots.joints.generation(i))
    }

    /// The index the next body added gets.
    pub(super) fn next_body(&self) -> usize {
        self.slots.bodies.next(self.bodies.len())
    }

    /// The index the next joint made gets.
    pub(super) fn next_joint(&self) -> usize {
        self.slots.joints.next(self.joints.len())
    }

    /// Adds a body's entry, at [`World::next_body`].
    pub(super) fn put_body(&mut self, entry: kn_body::BodyEntry) -> BodyId {
        let (i, again) = self.slots.bodies.put(&mut self.bodies, entry);
        if again {
            // The still bodies' boxes are kept by index: another body stands at this one.
            self.moves += 1;
        }
        self.body_id(i)
    }

    /// Adds a joint's entry, at [`World::next_joint`].
    pub(super) fn put_joint(&mut self, entry: kn_articulation::JointEntry) -> usize {
        self.slots.joints.put(&mut self.joints, entry).0
    }

    /// Adds an external row's entry.
    pub(super) fn put_external(&mut self, entry: ExternalEntry) -> ExternalRowId {
        let (i, _) = self.slots.externals.put(&mut self.externals, entry);
        ExternalRowId(i, self.slots.externals.generation(i))
    }

    /// Adds a static body's pose; its static index.
    pub(super) fn put_static(&mut self, pose: Pose, body: usize) -> usize {
        if let Some(s) = self.slots.statics.pop()
            && let (Some(p), Some(b)) = (self.statics.get_mut(s), self.static_bodies.get_mut(s))
        {
            (*p, *b) = (pose, body);
            return s;
        }
        self.statics.push(pose);
        self.static_bodies.push(body);
        self.statics.len() - 1
    }

    /// Adds a tree, awake at the last step's end as a new tree reads; its index.
    pub(super) fn put_tree(&mut self, tree: Tree) -> usize {
        while let Some(i) = self.slots.trees.pop() {
            let Some(slot) = self.trees.get_mut(i).filter(|t| t.links.is_empty()) else { continue };
            // Counted with the awake: the trees past the last step's count are new, and this is not past it.
            self.awake_links += tree.links.len();
            *slot = tree;
            for flags in [&mut self.slept, &mut self.blocking_last] {
                if let Some(f) = flags.get_mut(i) {
                    *f = false;
                }
            }
            return i;
        }
        super::grow::push(&mut self.trees, tree);
        self.trees.len() - 1
    }

    /// Gives back tree `i`, emptied: nothing before the first removal ([`Slots::used`]).
    pub(super) fn free_tree(&mut self, i: usize) {
        if self.slots.used && self.trees.get(i).is_some_and(|t| t.links.is_empty()) && !self.slots.trees.contains(&i) {
            self.reloads.retain(|r| r.tree() != i);
            self.unmerged.retain(|&t| t != i);
            self.slots.trees.push(i);
        }
    }

    /// Gives back body `i`'s place, its joints broken and its tree emptied, and everything kept by its index.
    pub(super) fn free_body(&mut self, i: usize, was: Place) {
        if !self.slots.used {
            self.slots.used = true;
            // The trees joining bodies emptied until now, the first made taken first.
            for t in (0..self.trees.len()).rev() {
                self.free_tree(t);
            }
        }
        for j in 0..self.joints.len() {
            if self.joints.get(j).is_some_and(|e| e.parent == i || e.child == i) {
                self.free_joint(j);
            }
        }
        let on = |s: &Option<ExternalSide>| matches!(s, Some(ExternalSide::Body { body, .. }) if *body == i);
        for r in 0..self.externals.len() {
            if self.externals.get(r).is_some_and(|e| e.sides.iter().any(on)) {
                self.wake_external(r);
                self.free_external(r);
            }
        }
        if let Some(g) = self.groups.get_mut(i) {
            *g = 0;
        }
        if let Some(l) = self.layers.get_mut(i) {
            *l = super::ContactLayers::DEFAULT;
        }
        if let Some(p) = self.pressed.get_mut(i) {
            *p = super::loaded::Pressed::default();
        }
        if let Some(n) = self.now.get_mut(i) {
            *n = kn_contact::Now::default();
        }
        self.payloads.remove(&i);
        self.shifted.remove(&i);
        self.stood.remove(&i);
        self.added.remove(&i);
        self.damping.remove(&i);
        self.damped.remove(&i);
        for pairs in [&mut self.jointed, &mut self.ignored, &mut self.parting] {
            pairs.retain(|&(a, b)| a != i && b != i);
        }
        self.pushes.retain(|&(b, _, _)| b != i);
        if let Some(cargo) = &mut self.cargo {
            cargo.forget_body(i);
        }
        match was {
            Place::Static(s) => self.slots.statics.push(s),
            Place::Link { tree, .. } => self.free_tree(tree),
            Place::Removed => {}
        }
        self.slots.bodies.free(i);
    }

    /// Gives back joint `j`'s place, broken: whatever was coupled to it stays uncoupled.
    pub(super) fn free_joint(&mut self, j: usize) {
        if let Some(e) = self.joints.get_mut(j) {
            e.place = JointPlace::Broken;
            (e.parent, e.child) = (usize::MAX, usize::MAX);
        }
        for c in &mut self.couplings {
            for term in c.terms.iter_mut().filter(|t| t.0 == j) {
                term.0 = usize::MAX;
            }
        }
        let on = |s: &Option<ExternalSide>| matches!(s, Some(ExternalSide::Dof { joint, .. }) if *joint == j);
        for r in 0..self.externals.len() {
            if self.externals.get(r).is_some_and(|e| e.sides.iter().any(on)) {
                self.wake_external(r);
                self.free_external(r);
            }
        }
        self.deferred_breaks.retain(|&(_, b)| b != j);
        self.yielding.remove(&j);
        self.bearings.remove(&j);
        self.drop_ball_stops(j);
        self.folding.remove(&j);
        if let Some(cargo) = &mut self.cargo {
            cargo.forget_joint(j);
        }
        self.slots.joints.free(j);
    }

    /// Gives back external row `r`'s place, and unties the rows that followed it.
    pub(super) fn free_external(&mut self, r: usize) {
        if let Some(e) = self.externals.get_mut(r) {
            *e = ExternalEntry::new([None; 3], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 });
        }
        for e in &mut self.externals {
            if e.partner == Some(r) {
                e.partner = None;
            }
            if e.coulomb.is_some_and(|c| c.normal == r) {
                e.coulomb = None;
            }
        }
        self.slots.externals.free(r);
    }

    /// Takes in another world's places (`absorb.rs`): its bodies at `map` here, its static bodies this world's own,
    /// its trees, joints and rows after `trees`, `joints` and `externals` of this one's.
    pub(super) fn absorb_slots(&mut self, other: &Self, map: &[usize], [trees, joints, externals]: [usize; 3]) {
        let moving = |i: usize| other.bodies.get(i).is_some_and(|e| !matches!(e.place, Place::Static(_)));
        self.slots.bodies.absorb(&other.slots.bodies, |i| map.get(i).copied().filter(|_| moving(i)));
        self.slots.joints.absorb(&other.slots.joints, |j| Some(j + joints));
        self.slots.externals.absorb(&other.slots.externals, |r| Some(r + externals));
        self.slots.trees.extend(other.slots.trees.iter().map(|t| t + trees));
        self.slots.used |= other.slots.used;
    }
}
