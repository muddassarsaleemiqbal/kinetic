//! The world's machines apart: what a joint, a coupling, an external row or a touch ties together is one machine, whatever else
//! there is beside it, and has a solver of its own. Their systems share no unknown, so each is as exact alone, and a row that
//! changes sides on one has only that one solved again (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 11.1, on
//! contact islands; `kn-constraint` splits the world's own rows so).
//!
//! Rows and touches come and go between steps. While each lies on one machine the split stands; the first that lies across two has
//! it made anew, and what ties them then holds them as one until the world's structure or its sleep changes.

use kn_articulation::{ExternalEntry, ExternalSide, JointPlace};
use kn_body::{Place, Pose, Si};
use kn_implicit::{BodyDesc, CouplingDesc, Model, Solver};
use kn_math::{DVec3, UnionFind};

use super::axles::Axles;
use super::{
    Built, Island, MachineRefusal, PASSES, Part, SHARED, Seat, Seats, Works, World, coordinate, joint, moving, rows,
};

/// A machine as it is put together.
#[derive(Default)]
struct Draft {
    model: Model,
    bodies: Vec<Part>,
    still: Vec<(usize, usize)>,
    joints: Vec<(usize, usize)>,
    couplings: Vec<usize>,
}

impl Draft {
    /// Whether it is the machine that `had` is, its own solver's, in a world of the same structure.
    fn like(&self, had: &Island) -> bool {
        let of = |parts: &[Part]| parts.iter().map(|p| (p.tree, p.link)).collect::<Vec<_>>();
        matches!(had.works, Works::Whole(_))
            && of(&self.bodies) == of(&had.bodies)
            && (&self.still, &self.joints, &self.couplings) == (&had.still, &had.joints, &had.couplings)
    }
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

    /// Gives each machine its rows, which are its own until the world is edited; `false` where one ties two of them together.
    fn share_rows(&self, built: &mut Built) -> bool {
        let Built { islands, seats } = built;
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
            // One of a machine that is not here.
            if self.trees_of_row(e).any(|t| seats.tree.get(t).copied().flatten().is_none()) {
                seats.row.push(None);
                continue;
            }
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
            seats.row.push(Some((at, island.own.len())));
            island.own.push(i);
        }
        true
    }

    /// Gives each machine its touches as they stand; `false` where one ties two of them together.
    pub(super) fn share_touches(&self, built: &mut Built) -> bool {
        let Built { islands, seats } = built;
        islands.iter_mut().for_each(|island| island.touches.clear());
        for (i, pair) in self.contacts.pairs().iter().enumerate().filter(|(_, p)| p.len_points() > 0) {
            let [a, b] = [pair.a, pair.b].map(|b| seats.seat(b).map(|s| s.island));
            let Some(at) = a.or(b) else { continue };
            // Another machine's, or one's that is not here.
            let other = |(b, on): (usize, Option<usize>)| on.map_or(self.awake_tree(b).is_some(), |i| i != at);
            if [(pair.a, a), (pair.b, b)].into_iter().any(other) {
                return false;
            }
            let Some(island) = islands.get_mut(at) else { continue };
            // Shafts that something touches are bodies like any other.
            if matches!(island.works, Works::Axles(_)) {
                return false;
            }
            island.touches.push(i);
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
        for rope in &self.ropes {
            tie(&mut rope.nodes.iter().filter_map(|n| self.awake_tree(n.body)));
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

    /// The working copy of every machine that the solver takes, `None` where it takes none, and what keeps the first of the others
    /// from it. A machine that `old`, a copy of this same structure, has too goes on as it stands there: only what sleeps, touches
    /// or has rows elsewhere has changed, which is no matter to it.
    pub(super) fn machines(&self, old: Option<Built>) -> (Option<Built>, Option<MachineRefusal>) {
        let (tree, count, first) = self.taken_apart();
        (if count > 0 || first.is_none() { self.copy_of(tree, count, old) } else { None }, first)
    }

    /// Each tree's machine among those that the solver takes, how many they are, and what keeps the first of the others from it.
    fn taken_apart(&self) -> (Vec<Option<usize>>, usize, Option<MachineRefusal>) {
        let (mut tree, count) = self.machines_apart();
        let refused = self.refusals(&tree, count);
        let first = refused.iter().copied().flatten().next();
        if first.is_none() {
            return (tree, count, None);
        }
        // Those that it takes, numbered anew.
        let mut taken = 0;
        let number: Vec<Option<usize>> = refused
            .iter()
            .map(|r| {
                taken += usize::from(r.is_none());
                r.is_none().then(|| taken - 1)
            })
            .collect();
        for slot in &mut tree {
            *slot = slot.and_then(|i| number.get(i).copied().flatten());
        }
        (tree, taken, first)
    }

    /// What keeps the solver from each of the `count` machines that the trees are on by `tree`; a rope, a stop or a part of another
    /// kind on one is no matter to the rest.
    fn refusals(&self, tree: &[Option<usize>], count: usize) -> Vec<Option<MachineRefusal>> {
        let mut refused = vec![None; count.max(1)];
        let mut refuse = |t: Option<usize>, why: MachineRefusal| {
            let at = t.and_then(|t| tree.get(t).copied().flatten());
            if let Some(slot) = at.and_then(|i| refused.get_mut(i)) {
                slot.get_or_insert(why);
            }
        };
        for t in self.ropes.iter().flat_map(|r| &r.nodes).map(|n| self.awake_tree(n.body)) {
            refuse(t, MachineRefusal::Rope);
        }
        for e in self.externals.iter().filter(|e| !rows::taken(e)) {
            refuse(self.trees_of_row(e).next(), MachineRefusal::Row);
        }
        let on = |j: usize| self.trees_of_joint(j).next();
        for &j in self.locks.keys().chain(self.yielding.keys()).chain(self.ball_stops.keys()) {
            refuse(on(j), MachineRefusal::Held);
        }
        for c in self.couplings.iter().filter(|c| c.compliant.is_some()) {
            refuse(c.terms.iter().find_map(|&(j, _)| on(j)), MachineRefusal::Coupling);
        }
        // The solver has no system for a body that neither a joint nor a row holds, so nothing slows it there.
        let held = self.held(tree, count);
        for (t, links) in self.trees.iter().map(|t| &t.links).enumerate() {
            let slowed = || links.iter().any(|l| l.damping != Si::ZERO);
            let by_itself = |t: usize| !tree.get(t).copied().flatten().is_some_and(|i| held.get(i) == Some(&true));
            if links.iter().any(|l| l.added != Si::ZERO) || slowed() && by_itself(t) {
                refuse(Some(t), MachineRefusal::Fluid);
            }
        }
        for (j, e) in self.joints.iter().enumerate().filter(|(_, j)| holds(j.place)) {
            // A ball in a bearing rubs once it carries something, and the solver's balls hold no friction.
            let rubs = e.desc.kind == kn_articulation::JointKind::Ball && self.bearings.contains_key(&j);
            if rubs || joint(&e.desc, [(0, Pose::IDENTITY); 2], None).is_none() {
                refuse(on(j), MachineRefusal::Joint);
            }
        }
        refused
    }

    /// Which of the `count` machines that the trees are on by `tree` have a joint or a row.
    fn held(&self, tree: &[Option<usize>], count: usize) -> Vec<bool> {
        let mut held = vec![false; count.max(1)];
        let joints = self.joints.iter().enumerate().filter(|(_, j)| holds(j.place)).map(|(j, _)| j);
        let on = joints.filter_map(|j| self.trees_of_joint(j).next());
        for t in on.chain(self.externals.iter().filter_map(|e| self.trees_of_row(e).next())) {
            if let Some(slot) = tree.get(t).copied().flatten().and_then(|i| held.get_mut(i)) {
                *slot = true;
            }
        }
        held
    }

    /// The working copy of the `count` machines that the trees are on by `tree`.
    fn copy_of(&self, tree: Vec<Option<usize>>, count: usize, old: Option<Built>) -> Option<Built> {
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
                draft.bodies.push(Part {
                    tree: ti,
                    link: li,
                    body: at,
                    mass: l.mass,
                    inertia: l.inertia,
                    told: None,
                    slowed: false,
                });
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
        let mut touched = vec![false; drafts.len()];
        for pair in self.contacts.pairs().iter().filter(|p| p.len_points() > 0) {
            for seat in [pair.a, pair.b].into_iter().filter_map(|b| seats.seat(b)) {
                *touched.get_mut(seat.island)? = true;
            }
        }
        let (mut was, on) = old.map_or_else(Default::default, |o| (o.islands, o.seats.tree));
        let mut was: Vec<Option<Island>> = was.drain(..).map(Some).collect();
        let each = drafts.into_iter().zip(touched);
        let islands = each
            .map(|(d, touched)| {
                let axles = self.axles(&d.bodies, &d.joints, !d.couplings.is_empty() || touched);
                let had = d.bodies.first().and_then(|p| on.get(p.tree).copied().flatten()).and_then(|i| was.get_mut(i));
                match had.and_then(|i| i.take_if(|i| axles.is_none() && d.like(i))) {
                    Some(island) => Island { own: Vec::new(), ..island },
                    None => self.island(d, axles),
                }
            })
            .collect();
        let mut built = Built { islands, seats };
        if !(self.share_rows(&mut built) && self.share_touches(&mut built)) {
            return None;
        }
        for island in &mut built.islands {
            if let Works::Axles(axles) = &mut island.works {
                self.mark_steady(axles, &island.own);
            }
        }
        Some(built)
    }

    /// The machine of a draft, by its shafts alone where it is `axles`.
    fn island(&self, draft: Draft, axles: Option<Axles>) -> Island {
        let usual = kn_implicit::Settings::default();
        let settings = kn_implicit::Settings {
            step: self.settings.step.value(),
            gravity: self.settings.gravity,
            passes: PASSES,
            cargo: false,
            sleep: false,
            // Handing a car's few columns to other threads costs more than they do.
            shares: if draft.bodies.len() < SHARED { 1 } else { usual.shares },
            ..usual
        };
        let whole = || {
            let mut solver = Solver::new(&draft.model, settings);
            solver.set_track_reactions(true);
            Works::Whole(Box::new(solver))
        };
        let works = axles.map_or_else(whole, Works::Axles);
        let Draft { bodies, still, joints, couplings, .. } = draft;
        Island {
            works,
            bodies,
            still,
            joints,
            couplings,
            own: Vec::new(),
            touches: Vec::new(),
            rows: Vec::new(),
            out: false,
        }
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
