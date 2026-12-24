//! Free trees held together by loop joints alone, in flight: their momentum about their common centre kept as one closed
//! tree's is (`kn-articulation`, `closed.rs`, decisions §159).
//!
//! Such a group is one free body as much as a tree is: a machine whose hinge has been worn loose (`loose.rs`), two pieces
//! joined where neither is the other's root. Its loop joints' impulses are equal and opposite at one point, but the
//! positions the projection then moves (`½ h² a` a substep, inward on a body going round) move the links' momenta to new
//! lever arms: `δL = Σ δxᵢ × mᵢ vᵢ`, always the same way, about `½ h² ω²` of it a substep. Two cubes on a hinge between them
//! lost 4.3 % of their spin in 4 s at 2 rad/s.
//!
//! So the group's totals at the substep's start, carried on as a thrown body's, are given back at its end by the least
//! rigid motion of the whole group, which moves no joint: its centre by a shift, its momentum by a slide, its angular
//! momentum by a turn about the centre.

use std::collections::BTreeMap;

use kn_articulation::{JointPlace, TURN_SHARE, Totals};
use kn_body::Place;
use kn_math::{DMat3, DVec3, UnionFind};

use crate::Scene;
use crate::closed::unpushed;
use crate::rows::{Owner, Row, Side};
use crate::view::View;

/// The groups of free trees joined by loop joints at a substep's start.
#[derive(Debug, Default)]
pub(crate) struct Flights {
    /// Each tree's group, by tree.
    of: BTreeMap<usize, usize>,
    /// Each group's trees and totals; `None` once something outside is found to act on it.
    groups: Vec<Option<(Vec<usize>, Totals)>>,
}

impl Flights {
    /// Lets go of tree `t`'s group.
    fn open(&mut self, t: usize) {
        if let Some(g) = self.of.get(&t).and_then(|&g| self.groups.get_mut(g)) {
            *g = None;
        }
    }

    /// Whether `trees` are all of one group; a tree of none is not.
    fn together(&self, trees: impl Iterator<Item = Option<usize>>) -> bool {
        let mut group = None;
        for t in trees {
            let Some(g) = t.and_then(|t| self.of.get(&t)) else { return false };
            if group.is_some_and(|k| k != g) {
                return false;
            }
            group = Some(g);
        }
        group.is_some()
    }
}

impl Flights {
    /// Whether there is none.
    pub(crate) fn is_empty(&self) -> bool {
        self.groups.is_empty()
    }
}

impl Scene<'_> {
    /// The groups of awake free trees nothing pushes, joined to each other by loop joints, with what they have now.
    pub(crate) fn flights(&self) -> Flights {
        let mut out = Flights::default();
        let ends = |j: &kn_articulation::JointEntry| (self.tree_of(j.parent), self.tree_of(j.child));
        let joined = |j: &&kn_articulation::JointEntry| {
            j.place == JointPlace::Loop && matches!(ends(j), (Some(a), Some(b)) if a != b)
        };
        if !self.loop_joints().any(|j| joined(&j)) {
            return out;
        }
        let mut sets = UnionFind::new(self.trees.len());
        for j in self.loop_joints().filter(joined) {
            if let (Some(a), Some(b)) = ends(j) {
                sets.join(a, b);
            }
        }
        let mut members: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for j in self.loop_joints().filter(joined) {
            for t in [ends(j).0, ends(j).1].into_iter().flatten() {
                let list = members.entry(sets.find(t)).or_default();
                if let Err(at) = list.binary_search(&t) {
                    list.insert(at, t);
                }
            }
        }
        for trees in members.into_values() {
            let whole = trees.iter().map(|&t| self.trees.get(t).filter(|t| !t.asleep && unpushed(t))?.totals());
            let Some(totals) = whole.collect::<Option<Vec<Totals>>>() else { continue };
            let Some(total) = totals.into_iter().reduce(Totals::with) else { continue };
            out.of.extend(trees.iter().map(|&t| (t, out.groups.len())));
            out.groups.push(Some((trees, total)));
        }
        out
    }

    /// Lets go of each group something outside it acts on: a row that is not between its own trees, a contact with
    /// anything else, a rope, a body its loop joints hang from.
    fn close_flights(&self, flights: &mut Flights, rows: &[Vec<Row>]) {
        let tree = |body: usize| self.tree_of(body);
        for row in rows.iter().flatten() {
            let mut sides = row.sides.iter().filter_map(|s| match *s {
                Side::Body { tree, .. } | Side::Dof { tree, .. } => Some(tree),
                Side::Still => None,
            });
            let own = match row.owner {
                Owner::Contact { .. } => row.sides.iter().filter(|s| matches!(s, Side::Body { .. })).count() == 2,
                Owner::Loop { joint, .. }
                | Owner::Loose { joint, .. }
                | Owner::Limit { joint, .. }
                | Owner::JointFriction { joint, .. } => self
                    .joints
                    .get(joint)
                    .is_some_and(|j| flights.together([tree(j.parent), tree(j.child)].into_iter())),
                Owner::Coupling(ci) => self.coupling_tree(ci).is_some(),
                Owner::Rope { .. } | Owner::External(_) => false,
            };
            if !(own && flights.together(sides.clone().map(Some))) {
                sides.by_ref().for_each(|t| flights.open(t));
            }
        }
        for j in self.loop_joints() {
            let ends = [tree(j.parent), tree(j.child)];
            if !flights.together(ends.into_iter()) {
                ends.into_iter().flatten().for_each(|t| flights.open(t));
            }
        }
        // The packed solver's contacts and ropes stand in no row here.
        for pair in self.contacts.pairs().iter().filter(|p| !self.contacts.points_of(p).is_empty()) {
            let ends = [tree(pair.a), tree(pair.b)];
            if !flights.together(ends.into_iter()) {
                ends.into_iter().flatten().for_each(|t| flights.open(t));
            }
        }
        for node in self.ropes.iter().flat_map(|r| &r.nodes) {
            if let Some(Place::Link { tree, .. }) = self.bodies.get(node.body).map(|b| b.place) {
                flights.open(tree);
            }
        }
    }

    /// Gives each group nothing outside acted on its start's totals back (module documentation).
    pub(crate) fn keep_flights(&mut self, mut flights: Flights, rows: &[Vec<Row>], h: f64) {
        if flights.groups.is_empty() {
            return;
        }
        self.close_flights(&mut flights, rows);
        let (g, statics) = (self.settings.gravity, self.statics);
        let mut moved = false;
        for (trees, start) in flights.groups.into_iter().flatten() {
            let of = |f: &dyn Fn(&kn_articulation::Tree) -> Option<Totals>| {
                trees.iter().filter_map(|&t| self.trees.get(t).and_then(f)).reduce(Totals::with)
            };
            let Some(now) = of(&|t| t.totals()) else { continue };
            let want = start.after(g, h);
            // About the centre as it stands; a shift of the whole, its slide with it, turns nothing about it.
            let lock = trees
                .iter()
                .filter_map(|&t| self.trees.get(t))
                .fold(DMat3::ZERO, |s, t| s + t.turned_as_one(now.centre));
            let lost = want.angular - now.angular;
            let det = lock.determinant();
            let mut turn = if det.is_finite() && det > 0.0 { lock.inverse() * lost } else { DVec3::ZERO };
            let energy: f64 =
                trees.iter().filter_map(|&t| self.trees.get(t)).map(kn_articulation::Tree::kinetic_energy).sum();
            if 0.5 * turn.dot(lost) > TURN_SHARE * energy {
                turn = DVec3::ZERO;
            }
            let (shift, slide) = (want.centre - now.centre, (want.linear - now.linear) / now.mass);
            if !(turn.is_finite() && shift.is_finite() && slide.is_finite()) {
                continue;
            }
            for &t in &trees {
                if let Some(t) = self.trees.get_mut(t) {
                    t.move_as_one(shift, now.centre + shift, (turn, slide), statics);
                }
            }
            moved = true;
        }
        if moved {
            self.lone_take_back(false);
            self.lone_take_back(true);
        }
    }
}
