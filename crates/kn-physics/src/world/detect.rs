//! Contact detection for a step: the broad phase's candidate pairs and the narrow phase's points (`kn-contact`),
//! over each body as it was at the step's start (`now.rs`).

use kn_articulation::{JointKind, Parent};
use kn_body::Place;
use kn_body::profile::phase;
use rayon::prelude::*;

use super::World;

impl World {
    /// Candidate pairs (lower body first), sorted: their bounds overlap, at least one side is a link, no joint joins
    /// them or their welds (`may_touch`), they are not welded to each other through other links, they are not told to
    /// ignore each other, and a break did not leave them inside each other (`parting`).
    pub(crate) fn broad_phase(&mut self) -> Vec<(usize, usize)> {
        let mut broad = core::mem::take(&mut self.broad);
        let mut now = core::mem::take(&mut self.now);
        let world: &Self = self;
        let dt = world.span();
        phase("broad.bounds", || {
            let pushed = world.pushed_trees();
            broad.refresh(&mut now, (&world.bodies, &world.groups), world.moves, dt, |b| world.now_of(b, &pushed))
        });
        self.now = now;
        let shut = self.shut_pairs();
        let pairs = broad.pairs(&self.now, shut.as_deref().unwrap_or(&self.jointed), &self.ignored, &self.groups);
        self.broad = broad;
        // Pieces a break left inside each other collide once they are apart (`parting.rs`).
        self.part();
        self.sifted(pairs)
    }

    /// The contacts of the bodies alone that have strayed from the paths the last search of every body took them to follow, found again; every other pair stands
    /// (`kn-contact`, `broad/strayed.rs`). `false`, with nothing changed, where every body has to be searched for.
    pub(super) fn detect_strayed(&mut self) -> bool {
        let mut now = core::mem::take(&mut self.now);
        let world: &Self = self;
        let (times, pushed) = (world.since_found(), world.pushed_trees());
        let strayed = world.broad.strayed(&mut now, &world.bodies, world.moves, times, |b| world.now_of(b, &pushed));
        self.now = now;
        let Some(strayed) = strayed else { return false };
        if strayed.is_empty() {
            return true;
        }
        let dt = self.span();
        let (pairs, of) = phase("broad", || {
            let mut broad = core::mem::take(&mut self.broad);
            broad.refresh_strayed(&self.now, (&self.bodies, &self.groups), &strayed, (times.0, dt));
            let mut of = vec![false; self.bodies.len()];
            for &b in &strayed {
                if let Some(of) = of.get_mut(b) {
                    *of = true;
                }
            }
            let shut = self.shut_pairs();
            let jointed = shut.as_deref().unwrap_or(&self.jointed);
            let pairs = broad.pairs_of(&of, &self.now, jointed, &self.ignored, &self.groups);
            self.broad = broad;
            (self.sifted(pairs), of)
        });
        phase("narrow", || {
            let side = |b: usize| of.get(b).copied().unwrap_or(false);
            let at = (self.now.as_slice(), self.bodies.as_slice());
            let stale = kn_contact::stale(&self.contacts, &of, at, kn_units::Seconds::new(dt));
            let mut runs = Vec::new();
            // Those that keep to their paths and touch, or may: they are still candidates, and their faces have turned past one another.
            let mut pairs = pairs;
            for (i, p) in self.contacts.pairs().iter().enumerate().filter(|&(i, _)| stale.get(i) == Some(&true)) {
                runs.push(i);
                if !side(p.a) && !side(p.b) {
                    pairs.push((p.a, p.b));
                }
            }
            pairs.par_sort_unstable();
            let ctx = (self.now.as_slice(), self.bodies.as_slice(), dt);
            kn_contact::narrow_active(&mut self.contacts, &mut self.spare_contacts, &mut runs, &pairs, ctx);
            self.fold_contacts();
        });
        self.forget_schedule();
        self.active.scheduled += 1;
        true
    }

    /// Candidate `pairs` without those that something in the world keeps apart: layers, a break's parting, a rope's nodes, welds.
    fn sifted(&mut self, mut pairs: Vec<(usize, usize)>) -> Vec<(usize, usize)> {
        // Bodies whose layers keep them apart (`layers.rs`).
        if !self.layers.is_empty() {
            pairs.retain(|&(a, b)| self.layers_allow(a, b));
        }
        if !self.parting.is_empty() {
            pairs.retain(|pair| self.parting.binary_search(pair).is_err());
        }
        // A rope's mass nodes touch nothing (`rope_nodes.rs`).
        if !self.rope_nodes.made.is_empty() {
            pairs.retain(|&(a, b)| !self.rope_nodes.has(a) && !self.rope_nodes.has(b));
        }
        let structure = self.touching();
        let refresh_welded =
            self.active.welded.as_ref().is_none_or(|(s, v)| *s != structure || v.len() != self.bodies.len());
        if refresh_welded {
            let table: Vec<Option<(usize, usize)>> = (0..self.bodies.len()).map(|b| self.welded_to(b)).collect();
            self.active.welded = Some((structure, table));
        }
        if let Some((_, welded)) = &self.active.welded {
            pairs.retain(|&(a, b)| self.may_touch(welded.get(a).copied().flatten(), welded.get(b).copied().flatten()));
        } else {
            pairs.retain(|&(a, b)| self.may_touch(self.welded_to(a), self.welded_to(b)));
        }
        pairs
    }

    /// Whether two bodies with these welds (`welded_to`) may touch: not when welded to the same link, nor when one's
    /// weld hangs on its joint from the other's. A weld is one rigid body, so the joint between two welds joins them
    /// as it joins its own two bodies, which never collide (`jointed`), as MuJoCo's parent filter keeps a body's geoms
    /// from its parent's (MuJoCo documentation, Computation, Collision detection). A contact across it, between a body welded to
    /// the joint's child and one welded to its parent, is blocked along its normal by the joint where the joint passes
    /// near it: its mass was a cancelling sum's rounding (3e10 against links of a few kg) and its push-out of a
    /// millimetre spun a chain's links to 2e4 rad/s in its first step (fuzz seed 100488, #43; `kn-physics` test
    /// `a_plate_hinged_on_a_weld_beside_a_rod_does_not_collide_with_the_rod`).
    pub(super) fn may_touch(&self, a: Option<(usize, usize)>, b: Option<(usize, usize)>) -> bool {
        let (Some((tree, la)), Some((tb, lb))) = (a, b) else { return true };
        if tree != tb {
            return true;
        }
        let up = |link: usize| match self.trees.get(tree).and_then(|t| t.links.get(link)).map(|l| l.parent) {
            Some(Parent::Link(p)) => self.weld_of(tree, p),
            _ => None,
        };
        // A folding joint's two sides touch away from it (`folding.rs`).
        la != lb
            && (up(la) != Some(lb) || self.hangs_folding(tree, la))
            && (up(lb) != Some(la) || self.hangs_folding(tree, lb))
    }

    /// The link `link` of tree `tree` is welded to (`welded_to`).
    pub(super) fn weld_of(&self, tree: usize, mut link: usize) -> Option<usize> {
        let t = self.trees.get(tree)?;
        while let Some(l) = t.links.get(link) {
            match (l.parent, l.joint) {
                (Parent::Link(p), Some((_, desc))) if matches!(desc.kind, JointKind::Fixed) => link = p,
                _ => break,
            }
        }
        Some(link)
    }

    /// The tree and link a body is welded to: up from its link through fixed joints to the first link that moves on
    /// its joint (or the root). Two links welded to the same one cannot move apart, so a contact between them moves
    /// nothing: its response was rounding in a cancelling sum, and the impulse it gave sent a folded chain of 1 g
    /// links to NaN in its first step (core stress gate, the fuzzer; `kn-physics` test
    /// `links_welded_across_each_other_do_not_collide`). `None` for a body that is not a tree's link.
    pub(super) fn welded_to(&self, body: usize) -> Option<(usize, usize)> {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return None };
        Some((tree, self.weld_of(tree, link)?))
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
        let pushed = world.pushed_trees();
        let out = world.broad.track(&mut now, &world.bodies, world.moves, times, |b| world.now_of(b, &pushed));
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
        let pushed = self.pushed_trees();
        self.lone.general_trees.iter().filter_map(|&t| self.trees.get(t)).any(|t| {
            t.links.iter().any(|l| {
                let mut out = false;
                let mut look = |b: usize| {
                    out |= self
                        .bodies
                        .get(b)
                        .is_none_or(|e| self.broad.escaped(b, e, &self.now_of(b, &pushed), elapsed, step));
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
        self.fold_contacts();
    }
}
