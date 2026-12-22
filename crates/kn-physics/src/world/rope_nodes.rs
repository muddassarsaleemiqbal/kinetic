//! A rope's mass nodes in the world (`kn-rope`, `nodes.rs`; #104): each a point body the rope owns, a free single
//! link in a tree of its own that no contact reaches, hidden from [`World::bodies`]. The rope's rows hold it as they
//! hold any lone body at a span's end, gravity moves it through the free motion, and it sleeps with its rope.
//!
//! Nodes are split in and merged out at a step's end, once the step's tensions are known and before the sleep update
//! reads the trees, so a step always solves the rope it began with. A node's body is never removed: one taken off its
//! rope is parked (still, asleep, out of every list) and made a node again by the next split, so a rope that sags and
//! straightens again and again does not grow the world.

use kn_articulation::Tree;
use kn_body::{BodyEntry, Place, Pose};
use kn_geom::Shape;
use kn_math::DVec3;
use kn_rope::{Lump, MERGE_BEND, MERGE_RATIO, accrete, given_back, merge_parts, restore};

use super::World;
use crate::Material;

/// A node's radius, m: its shape bounds it in the broad phase (where its pairs are dropped) and gives its inertia,
/// which nothing turns, as the rope pulls through its centre.
const RADIUS: f64 = 0.01;

/// The world's mass-node bodies.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct RopeNodes {
    /// Every body ever made a mass node, by index, sorted: on a rope or parked.
    pub(crate) made: Vec<usize>,
    /// Those parked, off every rope, in the order they were parked: the last is made a node first.
    pub(crate) parked: Vec<usize>,
}

impl RopeNodes {
    /// Whether body `b` was made a mass node.
    pub(crate) fn has(&self, b: usize) -> bool {
        !self.made.is_empty() && self.made.binary_search(&b).is_ok()
    }
}

impl World {
    /// Splits in and merges out every awake rope's mass nodes (see the module), after bringing each node's mass to its
    /// share of the spans either side of it as rope has moved onto or off its rims.
    pub(crate) fn update_rope_nodes(&mut self) {
        if self.ropes.iter().all(|r| r.density <= 0.0 || r.segments.is_empty()) {
            return;
        }
        let g = self.settings.gravity;
        for ri in 0..self.ropes.len() {
            let wanted = self.ropes.get(ri).is_some_and(|r| r.density > 0.0 && !r.segments.is_empty());
            if !wanted || !self.rope_awake(ri) {
                continue;
            }
            self.sync_node_masses(ri);
            self.merge_nodes(ri, g);
            self.split_spans(ri, g);
        }
    }

    /// Whether any of rope `ri`'s bodies is awake.
    fn rope_awake(&self, ri: usize) -> bool {
        self.ropes.get(ri).is_some_and(|r| {
            r.nodes.iter().any(|n| self.tree_of(n.body).and_then(|t| self.trees.get(t)).is_some_and(|t| !t.asleep))
        })
    }

    /// Brings each of rope `ri`'s mass nodes to its share of the rope (`Rope::node_mass`): a node that gains mass
    /// keeps its momentum, the rope it gains having come in at its speed; one that loses mass keeps its velocity, the
    /// rope it loses taking its own momentum away. Neither gains kinetic energy.
    fn sync_node_masses(&mut self, ri: usize) {
        let Some(r) = self.ropes.get(ri) else { return };
        let wanted: Vec<(usize, f64)> = (0..r.nodes.len())
            .filter(|&i| r.is_mass(i))
            .filter_map(|i| Some((r.nodes.get(i)?.body, r.node_mass(i))))
            .collect();
        for (body, mass) in wanted {
            let lump = self.lump(body);
            if lump.mass == mass {
                continue;
            }
            let v = if mass > lump.mass { accrete(lump, mass - lump.mass, DVec3::ZERO) } else { lump.v };
            self.set_node(body, mass, v);
        }
    }

    /// Merges out rope `ri`'s mass nodes that are hauled into an end or rim, that are pulled too tight for a substep to follow, or whose neighbours are mass nodes, the
    /// span they would make would not be split again, and taking the node out gains no energy (`kn-rope`, `nodes.rs`).
    fn merge_nodes(&mut self, ri: usize, g: DVec3) {
        let count = self.ropes.get(ri).map_or(0, |r| r.nodes.len());
        let h = self.settings.substep_length(self.settings.substeps).value();
        for i in (1..count.saturating_sub(1)).rev() {
            let Some(r) = self.ropes.get(ri) else { return };
            if !r.is_mass(i) {
                continue;
            }
            let Some((before, after)) = r.neighbours(i) else { continue };
            let lumps = [before, i, after].map(|k| r.nodes.get(k).map_or_else(Lump::default, |m| self.lump(m.body)));
            let parts = if r.is_mass(before) && r.is_mass(after) {
                let frees = [before, i].map(|k| r.segments.get(k).map_or(0.0, |s| s.free));
                let [a, n, b] = lumps;
                Some(merge_parts(a, n, b, frees, r.stiffness, r.density, g))
            } else {
                None
            };
            let wanted = match parts {
                Some(parts) => {
                    parts.iter().sum::<f64>() <= 0.0
                        && r.merged_ratio(i, g).is_some_and(|x| x < MERGE_RATIO)
                        && r.bend(i).is_some_and(|x| x <= MERGE_BEND)
                }
                None => false,
            };
            let tight = r.too_tight(i, h);
            if wanted || tight || r.forced_merge(i) {
                let back = if tight { 0.0 } else { parts.map_or(0.0, given_back) };
                self.merge_node(ri, i, lumps[1], back);
            }
        }
    }

    /// Takes mass node `i`, as it stood and moved (`n`), off rope `ri`: its neighbours that are mass nodes take their
    /// shares of it with its momentum and, both mass nodes, are given back `energy` J of the energy sticking lost
    /// ([`kn_rope::given_back`], [`kn_rope::restore`]); its body is parked.
    fn merge_node(&mut self, ri: usize, i: usize, n: Lump, energy: f64) {
        let Some(r) = self.ropes.get_mut(ri) else { return };
        let (Some(gone), Some((before, after))) = (r.nodes.get(i).map(|n| n.body), r.neighbours(i)) else { return };
        if !r.merge(i) {
            return;
        }
        let mut stuck: Vec<(usize, Lump)> = Vec::with_capacity(2);
        for k in [before, after.saturating_sub(1)] {
            let Some((body, mass)) =
                self.ropes.get(ri).filter(|r| r.is_mass(k)).and_then(|r| Some((r.nodes.get(k)?.body, r.node_mass(k))))
            else {
                continue;
            };
            let lump = self.lump(body);
            let v = if mass > lump.mass { accrete(lump, mass - lump.mass, n.v) } else { lump.v };
            stuck.push((body, Lump { at: lump.at, v, mass }));
        }
        if let [(_, a), (_, b)] = stuck.as_mut_slice() {
            let hint = n.v - (a.v + b.v) * 0.5;
            (a.v, b.v) = restore(*a, *b, hint, energy);
        }
        for (body, l) in stuck {
            self.set_node(body, l.mass, l.v);
        }
        self.park_node(gone);
    }

    /// Splits each of rope `ri`'s spans that sags past its tolerance at its chord's midpoint (`kn-rope`, `nodes.rs`):
    /// the new node moves as the span's mass did there, its neighbours that are mass nodes keep their velocities as
    /// their shares halve.
    fn split_spans(&mut self, ri: usize, g: DVec3) {
        let count = self.ropes.get(ri).map_or(0, |r| r.segments.len());
        for k in (0..count).rev() {
            self.split_span(ri, k, g);
        }
    }

    /// Splits rope `ri`'s span `k` if it sags past its tolerance ([`World::split_spans`]).
    fn split_span(&mut self, ri: usize, k: usize, g: DVec3) {
        let Some(r) = self.ropes.get(ri).filter(|r| r.wants_split(k, g)) else { return };
        let pose = |b: usize| self.pose_of(b);
        let Some((span, node)) = r.split_at(k, &pose, |b, p| self.velocity_at(b, p)) else { return };
        let body = self.make_node(node);
        if self.ropes.get_mut(ri).and_then(|r| r.split(k, span, body)).is_none() {
            self.park_node(body);
            return;
        }
        for j in [k, k + 2] {
            let Some((b, mass)) =
                self.ropes.get(ri).filter(|r| r.is_mass(j)).and_then(|r| Some((r.nodes.get(j)?.body, r.node_mass(j))))
            else {
                continue;
            };
            let v = self.lump(b).v;
            self.set_node(b, mass, v);
        }
    }

    /// A body's material velocity at world point `p` (zero for a static or removed body).
    pub(crate) fn velocity_at(&self, body: usize, p: DVec3) -> DVec3 {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, link }) => self.trees.get(tree).map_or(DVec3::ZERO, |t| t.point_velocity(link, p)),
            _ => DVec3::ZERO,
        }
    }

    /// Mass node `body` as a lumped mass: where its centre stands, its velocity and its mass.
    pub(crate) fn lump(&self, body: usize) -> Lump {
        let at = self.pose_of(body).position;
        let mass = match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, link }) => {
                self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| l.mass)
            }
            _ => 0.0,
        };
        Lump { at, v: self.velocity_at(body, at), mass }
    }

    /// Makes a mass node of `node`: a parked body taken up again, or a new one.
    fn make_node(&mut self, node: Lump) -> usize {
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        if let Some(b) = self.rope_nodes.parked.pop() {
            if let Some(Place::Link { tree: t, .. }) = self.bodies.get(b).map(|e| e.place)
                && let Some(slot) = self.trees.get_mut(t)
            {
                *slot = single(b, Pose::at(node.at), node.mass, node.v);
            }
            return b;
        }
        let id = self.bodies.len();
        super::grow::push(&mut self.trees, single(id, Pose::at(node.at), node.mass, node.v));
        let shape = Shape::Sphere { radius: kn_units::Meters::new(RADIUS) };
        let place = Place::Link { tree: self.trees.len() - 1, link: 0 };
        let entry = BodyEntry {
            skin: None,
            parts: None,
            film: kn_body::Film::DRY,
            push_out: None,
            shape,
            material: Material::STEEL,
            collider: kn_geom::collider(&shape),
            place,
            rider: None,
        };
        super::grow::push(&mut self.bodies, entry);
        self.rope_nodes.made.push(id);
        id
    }

    /// Gives mass node `body` a new mass and velocity where it stands.
    fn set_node(&mut self, body: usize, mass: f64, v: DVec3) {
        let at = self.pose_of(body);
        if let Some(Place::Link { tree, .. }) = self.bodies.get(body).map(|e| e.place)
            && let Some(slot) = self.trees.get_mut(tree)
        {
            *slot = single(body, at, mass, v);
            // The packed bodies' state no longer matches the trees.
            self.lone.resident = false;
            self.edits += 1;
            self.active.mass_edits += 1;
        }
    }

    /// Parks mass node `body`, off every rope: still and asleep where it stands.
    pub(super) fn park_node(&mut self, body: usize) {
        let at = self.pose_of(body);
        if let Some(Place::Link { tree, .. }) = self.bodies.get(body).map(|e| e.place)
            && let Some(slot) = self.trees.get_mut(tree)
        {
            let mass = slot.links.first().map_or(1.0, |l| l.mass);
            *slot = single(body, at, mass, DVec3::ZERO);
            slot.asleep = true;
        }
        self.contacts.retain(|a, b| a != body && b != body);
        self.rope_nodes.parked.push(body);
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
    }

    /// Parks the mass nodes of rope `ri` and cuts it (a body it ran over is gone).
    pub(super) fn cut_rope(&mut self, ri: usize) {
        let Some(r) = self.ropes.get(ri) else { return };
        let nodes: Vec<usize> =
            (0..r.nodes.len()).filter(|&i| r.is_mass(i)).filter_map(|i| r.nodes.get(i).map(|n| n.body)).collect();
        for b in nodes {
            self.park_node(b);
        }
        if let Some(r) = self.ropes.get_mut(ri) {
            r.cut();
        }
    }
}

/// A node's tree: one free link of `mass` at `pose` moving at `v`, its inertia a small sphere's.
fn single(body: usize, pose: Pose, mass: f64, v: DVec3) -> Tree {
    let inertia = DVec3::splat(0.4 * mass * RADIUS * RADIUS);
    Tree::single(body, pose, mass, inertia, DVec3::ZERO, v)
}
