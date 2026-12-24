//! The world's machines apart: what a joint, a coupling, an external row or a touch ties together is one machine, whatever else
//! there is beside it, and has a solver of its own. Their systems share no unknown, so each is as exact alone, and a row that
//! changes sides on one has only that one solved again (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 11.1, on
//! contact islands; `kn-constraint` splits the world's own rows so).
//!
//! Rows and touches come and go between steps. While each lies on one machine the split stands; the first that lies across two has
//! it made anew, and what ties them then holds them as one until the world's structure or its sleep changes.

use kn_articulation::{ExternalEntry, ExternalSide, JointPlace};
use kn_body::{Place, Pose};
use kn_implicit::{BodyDesc, CouplingDesc, Model, Solver};
use kn_math::{DVec3, UnionFind};

use super::{Built, Island, PASSES, Part, SHARED, Seat, Seats, World, coordinate, joint, moving};

/// A machine as it is put together.
#[derive(Default)]
struct Draft {
    model: Model,
    bodies: Vec<Part>,
    still: Vec<(usize, usize)>,
    joints: Vec<(usize, usize)>,
    couplings: Vec<usize>,
}

impl World {
    /// The tree of world body `b`, if it is awake in one.
    fn awake_tree(&self, b: usize) -> Option<usize> {
        match self.bodies.get(b)?.place {
            Place::Link { tree, .. } => self.trees.get(tree).filter(|t| !t.asleep).map(|_| tree),
            _ => None,
        }
    }

    /// The awake trees joint `j` hangs between.
    fn trees_of_joint(&self, j: usize) -> impl Iterator<Item = usize> {
        let ends = self.joints.get(j).map(|j| [j.parent, j.child]);
        ends.into_iter().flatten().filter_map(|b| self.awake_tree(b))
    }

    /// The awake trees the external row `e` ties together, with the rows it shares a friction circle with.
    fn trees_of_row<'a>(&'a self, e: &'a ExternalEntry) -> impl Iterator<Item = usize> + 'a {
        let beside =
            [e.partner, e.coulomb.map(|c| c.normal)].into_iter().flatten().filter_map(|i| self.externals.get(i));
        core::iter::once(e).chain(beside).flat_map(|e| e.sides.iter().flatten()).flat_map(|side| {
            let (body, joint) = match *side {
                ExternalSide::Body { body, .. } => (self.awake_tree(body), None),
                ExternalSide::Dof { joint, .. } => (None, Some(self.trees_of_joint(joint))),
            };
            body.into_iter().chain(joint.into_iter().flatten())
        })
    }

    /// Gives each machine its rows and its touches as they stand; `false` where one ties two of them together.
    pub(super) fn share(&self, built: &mut Built) -> bool {
        let Built { islands, seats } = built;
        for island in islands.iter_mut() {
            island.own.clear();
            island.touches.clear();
        }
        // The machine of a row's sides, and whether they are all on it.
        let of = |e: &ExternalEntry| {
            let mut sides = e.sides.iter().flatten().filter_map(|side| match *side {
                ExternalSide::Body { body, .. } => seats.body.get(body).copied().flatten().map(|s| s.island),
                ExternalSide::Dof { joint, .. } => seats.joint.get(joint).copied().flatten().map(|j| j.0),
            });
            let first = sides.next();
            (first, sides.all(|i| Some(i) == first))
        };
        seats.row.clear();
        for (i, e) in self.externals.iter().enumerate() {
            let (mut at, mut whole) = of(e);
            // With the rows that it shares a friction circle with.
            for beside in [e.partner, e.coulomb.map(|c| c.normal)].into_iter().flatten() {
                let Some((other, _)) = self.externals.get(beside).map(of) else { continue };
                whole &= at.is_none() || other.is_none() || at == other;
                at = at.or(other);
            }
            // One that lies on nothing that moves is the first's.
            let at = at.unwrap_or(0);
            let Some(island) = islands.get_mut(at).filter(|_| whole) else { return false };
            seats.row.push((at, island.own.len()));
            island.own.push(i);
        }
        for (i, pair) in self.contacts.pairs().iter().enumerate().filter(|(_, p)| p.len_points() > 0) {
            let [a, b] = [pair.a, pair.b].map(|b| seats.seat(b).map(|s| s.island));
            let Some(at) = a.or(b) else { continue };
            if b.is_some_and(|b| b != at) {
                return false;
            }
            if let Some(island) = islands.get_mut(at) {
                island.touches.push(i);
            }
        }
        true
    }

    /// Each awake tree's machine, numbered as their first trees come, and how many there are.
    fn machines_apart(&self) -> (Vec<Option<usize>>, usize) {
        let mut sets = UnionFind::new(self.trees.len());
        let mut tie = |trees: &mut dyn Iterator<Item = usize>| {
            if let Some(first) = trees.next() {
                trees.for_each(|t| {
                    sets.join(first, t);
                });
            }
        };
        for (i, _) in self.joints.iter().enumerate().filter(|(_, j)| holds(j.place)) {
            tie(&mut self.trees_of_joint(i));
        }
        for c in &self.couplings {
            tie(&mut c.terms.iter().flat_map(|&(j, _)| self.trees_of_joint(j)));
        }
        for e in &self.externals {
            tie(&mut self.trees_of_row(e));
        }
        for pair in self.contacts.pairs().iter().filter(|p| p.len_points() > 0) {
            tie(&mut [pair.a, pair.b].into_iter().filter_map(|b| self.awake_tree(b)));
        }
        let mut number = vec![None; self.trees.len()];
        let mut count = 0;
        for (t, tree) in self.trees.iter().enumerate() {
            // A set is named by its lowest tree, which is numbered before the others.
            let root = sets.find(t);
            let of = number.get(root).copied().flatten().filter(|_| root != t).unwrap_or(count);
            if let Some(slot) = number.get_mut(t).filter(|_| !tree.asleep) {
                *slot = Some(of);
                count += usize::from(root == t);
            }
        }
        (number, count)
    }

    /// The working copy, `None` where a joint is not one the solver has rows for.
    pub(super) fn machines(&self) -> Option<Built> {
        let (tree, count) = self.machines_apart();
        let mut drafts: Vec<Draft> = Vec::new();
        // With nothing awake there is still one, for the rows that stand on what sleeps.
        drafts.resize_with(count.max(1), Draft::default);
        let mut body = vec![None; self.bodies.len()];
        for (ti, t) in self.trees.iter().enumerate() {
            let Some(island) = tree.get(ti).copied().flatten() else { continue };
            let draft = drafts.get_mut(island)?;
            for (li, l) in t.links.iter().enumerate() {
                let at = draft.model.bodies.len();
                *body.get_mut(l.body)? = Some(Seat { island, body: at, on: Pose::IDENTITY });
                for r in &l.riders {
                    *body.get_mut(r.body)? = Some(Seat { island, body: at, on: r.offset });
                }
                draft.bodies.push(Part { tree: ti, link: li, body: at, mass: l.mass, inertia: l.inertia, told: None });
                draft.model.bodies.push(moving(l.mass, l.inertia, l.pose));
            }
        }
        let mut seats = Seats { tree, body, joint: vec![None; self.joints.len()], row: Vec::new() };
        for (ji, j) in self.joints.iter().enumerate().filter(|(_, j)| holds(j.place)) {
            // Between two that stand still it moves nothing.
            let Some(island) = [j.parent, j.child].into_iter().find_map(|b| seats.seat(b)).map(|s| s.island) else {
                continue;
            };
            let draft = drafts.get_mut(island)?;
            let mut on = [(0, Pose::IDENTITY); 2];
            for (slot, b) in on.iter_mut().zip([j.parent, j.child]) {
                *slot = match seats.seat(b) {
                    Some(s) => (s.body, s.on),
                    None => (self.still_body(b, draft)?, Pose::IDENTITY),
                };
            }
            let start = match j.place {
                JointPlace::Tree { tree, link } => self.trees.get(tree)?.links.get(link).and_then(coordinate),
                _ => None,
            };
            let at = draft.model.joints.len();
            *seats.joint.get_mut(ji)? = Some((island, at));
            draft.joints.push((ji, at));
            draft.model.joints.push(joint(&j.desc, on, start.map(|(q, _)| q))?);
        }
        for (ci, c) in self.couplings.iter().enumerate() {
            let on = |j: usize| seats.joint.get(j).copied().flatten();
            let Some((island, _)) = c.terms.iter().find_map(|&(j, _)| on(j)) else { continue };
            let terms: Option<Vec<_>> = c.terms.iter().map(|&(j, r)| Some((on(j)?.1, r))).collect();
            let draft = drafts.get_mut(island)?;
            draft.model.couplings.push(CouplingDesc { terms: terms?, rest: c.rest });
            draft.couplings.push(ci);
        }
        let mut built = Built { islands: drafts.into_iter().map(|d| self.island(d)).collect(), seats };
        self.share(&mut built).then_some(built)
    }

    /// The machine of a draft.
    fn island(&self, draft: Draft) -> Island {
        let settings = kn_implicit::Settings {
            step: self.settings.step.value(),
            gravity: self.settings.gravity,
            passes: PASSES,
            cargo: false,
            sleep: false,
            // Handing a car's few columns to other threads costs more than they do.
            shares: usize::from(draft.bodies.len() < SHARED),
            ..kn_implicit::Settings::default()
        };
        let mut solver = Solver::new(&draft.model, settings);
        solver.set_track_reactions(true);
        let Draft { bodies, still, joints, couplings, .. } = draft;
        Island { solver, bodies, still, joints, couplings, own: Vec::new(), touches: Vec::new(), rows: Vec::new() }
    }

    /// The draft's model body for world body `b`, which stands still, or a sleeper: a fixed one. `None` if it is gone.
    fn still_body(&self, b: usize, draft: &mut Draft) -> Option<usize> {
        if let Some(&(_, at)) = draft.still.iter().find(|s| s.0 == b) {
            return Some(at);
        }
        if matches!(self.bodies.get(b)?.place, Place::Removed) {
            return None;
        }
        let at = draft.model.bodies.len();
        draft.model.bodies.push(BodyDesc { fixed: true, ..moving(0.0, DVec3::ZERO, self.pose_of(b)) });
        draft.still.push((b, at));
        Some(at)
    }
}

/// Whether a joint at `place` holds its two bodies by rows of its own.
fn holds(place: JointPlace) -> bool {
    !matches!(place, JointPlace::Broken | JointPlace::Welded { .. })
}
