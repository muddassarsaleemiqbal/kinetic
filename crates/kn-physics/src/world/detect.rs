//! Contact detection for a step: the broad phase's candidate pairs and the narrow phase's points (`kn-contact`),
//! over each body as it was at the step's start (`now.rs`).

use kn_articulation::{JointKind, Parent};
use kn_body::Place;
use kn_body::profile::phase;

use super::World;

impl World {
    /// Candidate pairs (lower body first), sorted: their bounds overlap, at least one side is a link, no joint joins
    /// them, they are not welded to each other through other links, and they are not told to ignore each other.
    pub(crate) fn broad_phase(&mut self) -> Vec<(usize, usize)> {
        let mut broad = core::mem::take(&mut self.broad);
        let mut now = core::mem::take(&mut self.now);
        let world: &Self = self;
        let dt = world.span();
        phase("broad.bounds", || broad.refresh(&mut now, &world.bodies, world.moves, dt, |b| world.now_of(b)));
        self.now = now;
        let mut pairs = broad.pairs(&self.now, &self.jointed, &self.ignored, &self.groups);
        self.broad = broad;
        // A rope's mass nodes touch nothing (`rope_nodes.rs`).
        if !self.rope_nodes.made.is_empty() {
            pairs.retain(|&(a, b)| !self.rope_nodes.has(a) && !self.rope_nodes.has(b));
        }
        let structure = self.structure();
        let refresh_welded =
            self.active.welded.as_ref().is_none_or(|(s, v)| *s != structure || v.len() != self.bodies.len());
        if refresh_welded {
            let table: Vec<Option<(usize, usize)>> = (0..self.bodies.len()).map(|b| self.welded_to(b)).collect();
            self.active.welded = Some((structure, table));
        }
        if let Some((_, welded)) = &self.active.welded {
            pairs.retain(|&(a, b)| {
                welded.get(a).copied().flatten().is_none_or(|w| welded.get(b).copied().flatten() != Some(w))
            });
        } else {
            pairs.retain(|&(a, b)| self.welded_to(a).is_none_or(|w| self.welded_to(b) != Some(w)));
        }
        pairs
    }

    /// The tree and link a body is welded to: up from its link through fixed joints to the first link that moves on
    /// its joint (or the root). Two links welded to the same one cannot move apart, so a contact between them moves
    /// nothing: its response was rounding in a cancelling sum, and the impulse it gave sent a folded chain of 1 g
    /// links to NaN in its first step (core stress gate, the fuzzer; `kn-physics` test
    /// `links_welded_across_each_other_do_not_collide`). `None` for a body that is not a tree's link.
    pub(super) fn welded_to(&self, body: usize) -> Option<(usize, usize)> {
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

    /// The time contacts are found for: `detect_steps` steps.
    pub(super) fn span(&self) -> f64 {
        self.settings.step.value() * f64::from(u32::try_from(self.settings.detect_steps.max(1)).unwrap_or(1))
    }

    /// Reads every body for a step that finds no contacts (`World::now`), and whether any awake body has left the
    /// bounds it was given when they were last found or strays from the path it was taken to follow
    /// (`kn-contact`, `Broad::track`).
    pub(crate) fn escaped(&mut self) -> bool {
        let mut now = core::mem::take(&mut self.now);
        let world: &Self = self;
        let times = world.since_found();
        let out = world.broad.track(&mut now, &world.bodies, world.moves, times, |b| world.now_of(b));
        self.now = now;
        out
    }

    /// The time since contacts were last found, at the step's start (the search read the poses at the start of the
    /// step it ran in), and the step's length.
    pub(crate) fn since_found(&self) -> (f64, f64) {
        let step = self.settings.step.value();
        (step * f64::from(u32::try_from(self.since_detect + 1).unwrap_or(u32::MAX)), step)
    }

    /// Whether any body of a tree the general solver stepped (by the last packing) has left the bounds its contacts
    /// were found for or strays from its path. The packed bodies are looked at as they are written back
    /// (`lone_finish`).
    pub(crate) fn general_escaped(&self) -> bool {
        let (elapsed, step) = self.since_found();
        self.lone.general_trees.iter().filter_map(|&t| self.trees.get(t)).any(|t| {
            t.links.iter().any(|l| {
                let mut out = false;
                let mut look = |b: usize| {
                    out |= self.bodies.get(b).is_none_or(|e| self.broad.escaped(b, e, &self.now_of(b), elapsed, step));
                };
                if l.riders.is_empty() {
                    look(l.body);
                }
                for r in &l.riders {
                    look(r.body);
                }
                out
            })
        })
    }

    /// Contact points for every candidate pair, warm-started from last step's points with the same features.
    pub(crate) fn narrow_phase(&mut self, pairs: &[(usize, usize)]) {
        let dt = self.span();
        kn_contact::narrow_phase(&mut self.contacts, &mut self.spare_contacts, pairs, &self.now, &self.bodies, dt);
    }
}
