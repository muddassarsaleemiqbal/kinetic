//! Contact detection for a step: the broad phase's candidate pairs and the narrow phase's points (`kn-contact`),
//! over each body as it was at the step's start (`now.rs`).

use kn_articulation::{JointKind, Parent};
use kn_body::Place;
use kn_body::profile::phase;

use super::World;

impl World {
    /// Candidate pairs (lower body first), sorted: their bounds overlap, at least one side is a link, no joint joins
    /// them, they are not welded to each other through other links, and they are not told to ignore each other.
    /// Each awake body's bounds are grown by how far it can move in `dt`, the time until contacts are next found.
    pub(crate) fn broad_phase(&mut self, dt: f64) -> Vec<(usize, usize)> {
        let mut broad = core::mem::take(&mut self.broad);
        let mut now = core::mem::take(&mut self.now);
        let world: &Self = self;
        phase("broad.bounds", || broad.refresh(&mut now, &world.bodies, world.moves, dt, |b| world.now_of(b)));
        self.now = now;
        let mut pairs = broad.pairs(&self.now, &self.jointed, &self.ignored, &self.groups);
        self.broad = broad;
        pairs.retain(|&(a, b)| self.welded_to(a).is_none_or(|w| self.welded_to(b) != Some(w)));
        pairs
    }

    /// The tree and link a body is welded to: up from its link through fixed joints to the first link that moves on
    /// its joint (or the root). Two links welded to the same one cannot move apart, so a contact between them moves
    /// nothing: its response was rounding in a cancelling sum, and the impulse it gave sent a folded chain of 1 g
    /// links to NaN in its first step (core stress gate, the fuzzer; `kn-physics` test
    /// `links_welded_across_each_other_do_not_collide`). `None` for a body that is not a tree's link.
    fn welded_to(&self, body: usize) -> Option<(usize, usize)> {
        let Some(Place::Link { tree, mut link }) = self.bodies.get(body).map(|b| b.place) else { return None };
        let t = self.trees.get(tree)?;
        while let Some(l) = t.links.get(link) {
            match (l.parent, l.joint) {
                (Parent::Link(p), Some((_, desc))) if matches!(desc.kind, JointKind::Fixed) => link = p,
                _ => break,
            }
        }
        Some((tree, link))
    }

    /// Contact points for every candidate pair, warm-started from last step's points with the same features; points
    /// are taken out to where the bodies can close in `dt`, the time until contacts are next found.
    pub(crate) fn narrow_phase(&mut self, pairs: &[(usize, usize)], dt: f64) {
        kn_contact::narrow_phase(&mut self.contacts, &mut self.spare_contacts, pairs, &self.now, &self.bodies, dt);
    }
}
