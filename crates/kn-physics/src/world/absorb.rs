//! One world taking in another: two islands that met, each stepped apart until then, joined into one world that goes
//! on as the two would have gone on had they always shared it (plan P1, islands stepped as tasks).
//!
//! The joined world holds the first world's bodies, trees, joints, couplings and ropes, then the second's, every index
//! of the second's moved on past the first's. The second's static bodies are the first's (the scene both stand in), so
//! they are not copied: whatever named one of them names the first's. Everything a world carries from one step to the
//! next comes too, so nothing restarts: kept contact impulses, joint impulses, sleep, still times, the broad phase's
//! kept boxes and paths. What a step rebuilds from scratch (the lone bodies' packing, the contact search's schedule,
//! the loops' weight shares) is dropped and rebuilt at the next step, as after any edit.

use kn_articulation::JointPlace;
use kn_body::Place;
use kn_math::DVec3;

use super::{BodyId, CouplingId, ExternalRowId, JointId, RopeId, World};

/// How a world taken in by another was renumbered ([`World::absorb`]): its ids' new values in the joined world.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Absorbed {
    /// Each body's id here, by its index there, and the generation its id there had.
    bodies: Vec<(BodyId, u32)>,
    joints: usize,
    couplings: usize,
    ropes: usize,
    externals: usize,
}

impl Absorbed {
    /// A body's id in the joined world (a static body's is the first world's of the same static index).
    #[must_use]
    pub fn body(&self, id: BodyId) -> BodyId {
        match self.bodies.get(id.0) {
            Some(&(here, generation)) if generation == id.1 => here,
            _ => BodyId(usize::MAX, 0),
        }
    }

    /// A joint's id in the joined world.
    #[must_use]
    pub const fn joint(&self, id: JointId) -> JointId {
        JointId(id.0 + self.joints, id.1)
    }

    /// A coupling's id in the joined world.
    #[must_use]
    pub const fn coupling(&self, id: CouplingId) -> CouplingId {
        CouplingId(id.0 + self.couplings)
    }

    /// A rope's id in the joined world.
    #[must_use]
    pub const fn rope(&self, id: RopeId) -> RopeId {
        RopeId(id.0 + self.ropes)
    }

    /// An external row's id in the joined world.
    #[must_use]
    pub const fn external_row(&self, id: ExternalRowId) -> ExternalRowId {
        ExternalRowId(id.0 + self.externals, id.1)
    }
}

/// Where a world's moving bodies are and how fast they go: an island's bounds, to tell when two islands may meet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extent {
    /// The box round every moving body's shape, world axes, m.
    pub min: DVec3,
    /// Its upper corner, m.
    pub max: DVec3,
    /// The fastest any point of a moving body goes: its centre's speed and its spin times its half diagonal, m/s.
    pub speed: f64,
}

impl Extent {
    /// Whether this extent, grown by `by`, and `other` overlap.
    #[must_use]
    pub fn near(&self, other: &Self, by: f64) -> bool {
        (self.min - other.max).max_element() <= by && (other.min - self.max).max_element() <= by
    }
}

/// Why a world cannot take in another.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AbsorbError {
    /// The two worlds are stepped differently (their settings or their merging of welded links differ).
    Settings,
    /// The second world's static bodies are not the first's, the same shapes at the same poses, first to last.
    Statics,
    /// The two have not taken the same number of steps, or are part way through a step's work differently: they
    /// were not stepped together.
    Steps,
    /// A kept contact of the second would have its sides swapped by the renumbering: a static body made after a
    /// moving body it touches.
    Order,
}

impl World {
    /// Where its moving bodies are and how fast they go ([`Extent`]); `None` with none.
    #[must_use]
    pub fn extent(&self) -> Option<Extent> {
        let mut out: Option<Extent> = None;
        self.each_moving_box(|min, max, speed| {
            out = Some(out.map_or(Extent { min, max, speed }, |x| Extent {
                min: x.min.min(min),
                max: x.max.max(max),
                speed: x.speed.max(speed),
            }));
        });
        out
    }

    /// Each moving body's box (round its shape at its pose, world axes, m), in body order.
    #[must_use]
    pub fn moving_boxes(&self) -> Vec<[DVec3; 2]> {
        let mut out = Vec::new();
        self.each_moving_box(|min, max, _| out.push([min, max]));
        out
    }

    /// Each moving body's box and the speed of its fastest point ([`Extent::speed`]), to `f`.
    fn each_moving_box(&self, mut f: impl FnMut(DVec3, DVec3, f64)) {
        for (i, e) in self.bodies.iter().enumerate() {
            if !matches!(e.place, Place::Link { .. }) {
                continue;
            }
            let (Some(pose), Some((v, w))) = (self.pose(self.body_id(i)), self.velocity(self.body_id(i))) else {
                continue;
            };
            let r = kn_math::DMat3::from_quat(pose.rotation);
            let local = e.shape.local_half_extents();
            let half = DVec3::new(r.row(0).abs().dot(local), r.row(1).abs().dot(local), r.row(2).abs().dot(local));
            f(pose.position - half, pose.position + half, v.length() + w.length() * local.length());
        }
    }

    /// Takes in `other`, a world stepped apart from this one until now, as module documentation says. Its bodies
    /// follow this world's, numbered on from this world's bodies in their order but for its static bodies, which
    /// are this world's; how its ids were renumbered is returned.
    ///
    /// # Errors
    ///
    /// [`AbsorbError`]; this world is left as it was.
    pub fn absorb(&mut self, other: &Self) -> Result<Absorbed, AbsorbError> {
        self.can_absorb(other)?;
        let map = self.body_map(other);
        let at = |b: usize| map.get(b).copied();
        let contacts = self.contacts.merged(&other.contacts, at).ok_or(AbsorbError::Order)?;
        let (bodies, trees, joints) = (self.bodies.len(), self.trees.len(), self.joints.len());
        let (couplings, ropes, externals) = (self.couplings.len(), self.ropes.len(), self.externals.len());
        let moving = |b: usize| other.bodies.get(b).is_some_and(|e| !matches!(e.place, Place::Static(_)));
        self.broad.absorb(bodies, &other.broad, moving);
        self.contacts = contacts;
        self.spare_contacts = kn_contact::ContactSet::default();
        self.take_bodies(other, &map, trees, joints);
        self.take_structure(other, &map, trees, joints);
        self.take_counts(other, trees);
        if let (Some(mine), Some(theirs)) = (self.cargo.as_mut(), other.cargo.as_ref()) {
            mine.absorb(theirs, &map, bodies, joints);
        }
        self.absorb_slots(other, &map, [trees, joints, externals]);
        let bodies = map.iter().enumerate().map(|(i, &b)| (self.body_id(b), other.body_id(i).1)).collect();
        Ok(Absorbed { bodies, joints, couplings, ropes, externals })
    }

    /// Whether `other` can be taken in ([`World::absorb`]'s errors).
    fn can_absorb(&self, other: &Self) -> Result<(), AbsorbError> {
        if self.settings != other.settings
            || self.composites != other.composites
            || self.cargo.as_ref().map(|c| c.settings) != other.cargo.as_ref().map(|c| c.settings)
        {
            return Err(AbsorbError::Settings);
        }
        let shared = |k: usize, &body: &usize| {
            let shape = |w: &Self, b: usize| w.bodies.get(b).map(|e| e.shape);
            self.statics.get(k) == other.statics.get(k)
                && self.static_bodies.get(k).is_some_and(|&mine| shape(self, mine) == shape(other, body))
        };
        if other.static_bodies.len() > self.static_bodies.len()
            || !other.static_bodies.iter().enumerate().all(|(k, b)| shared(k, b))
        {
            return Err(AbsorbError::Statics);
        }
        if self.steps != other.steps || self.impulse_step.to_bits() != other.impulse_step.to_bits() {
            return Err(AbsorbError::Steps);
        }
        Ok(())
    }

    /// Each of `other`'s bodies' index here once taken in: a static body's is this world's static body of its static
    /// index, every other body's the next after this world's.
    fn body_map(&self, other: &Self) -> Vec<usize> {
        let mut next = self.bodies.len();
        other
            .bodies
            .iter()
            .map(|e| match e.place {
                Place::Static(k) => self.static_bodies.get(k).copied().unwrap_or(usize::MAX),
                _ => {
                    next += 1;
                    next - 1
                }
            })
            .collect()
    }

    /// `other`'s moving bodies, their trees and the bodies' state at the step's start, renumbered.
    fn take_bodies(&mut self, other: &Self, map: &[usize], trees: usize, joints: usize) {
        let body = |b: usize| map.get(b).copied().unwrap_or(usize::MAX);
        let mut now: Vec<kn_contact::Now> = other
            .bodies
            .iter()
            .zip(&other.now)
            .filter(|(e, _)| !matches!(e.place, Place::Static(_)))
            .map(|(_, n)| kn_contact::Now { tree: n.tree.map(|t| t + trees), ..*n })
            .collect();
        self.now.resize(self.bodies.len(), kn_contact::Now::default());
        self.now.append(&mut now);
        for (b, e) in other.bodies.iter().enumerate() {
            let place = match e.place {
                Place::Static(_) => continue,
                Place::Link { tree, link } => Place::Link { tree: tree + trees, link },
                Place::Removed => Place::Removed,
            };
            self.bodies.push(kn_body::BodyEntry { place, ..e.clone() });
            if let Some(&l) = other.layers.get(b).filter(|&&l| l != super::ContactLayers::DEFAULT) {
                self.layers.resize(self.bodies.len(), super::ContactLayers::DEFAULT);
                if let Some(slot) = self.layers.last_mut() {
                    *slot = l;
                }
            }
            if let Some(&g) = other.groups.get(b).filter(|&&g| g != 0) {
                self.groups.resize(self.bodies.len(), 0);
                if let Some(slot) = self.groups.last_mut() {
                    *slot = g;
                }
            }
        }
        for (b, &p) in other.pressed.iter().enumerate().filter(|(_, p)| **p != super::loaded::Pressed::default()) {
            let b = body(b);
            if self.pressed.len() <= b && b < self.bodies.len() {
                self.pressed.resize(b + 1, super::loaded::Pressed::default());
            }
            if let Some(slot) = self.pressed.get_mut(b) {
                *slot = p;
            }
        }
        self.paced.take_in(&other.paced, body);
        self.trees.extend(other.trees.iter().map(|t| {
            let mut t = t.clone();
            for link in &mut t.links {
                link.body = body(link.body);
                if let Some((j, _)) = link.joint.as_mut() {
                    *j += joints;
                }
                for rider in &mut link.riders {
                    rider.body = body(rider.body);
                    if let Some((j, _)) = rider.weld.as_mut() {
                        *j += joints;
                    }
                }
            }
            t
        }));
        let pad = |v: &mut Vec<bool>, mine: usize, theirs: &[bool]| {
            v.resize(mine, false);
            v.extend_from_slice(theirs);
        };
        pad(&mut self.slept, trees, &other.slept);
        pad(&mut self.blocking_last, trees, &other.blocking_last);
    }

    /// `other`'s joints, couplings, ropes and contact filters, renumbered.
    fn take_structure(&mut self, other: &Self, map: &[usize], trees: usize, joints: usize) {
        let body = |b: usize| map.get(b).copied().unwrap_or(usize::MAX);
        self.joints.extend(other.joints.iter().map(|j| {
            let place = match j.place {
                JointPlace::Tree { tree, link } => JointPlace::Tree { tree: tree + trees, link },
                JointPlace::Welded { tree, link } => JointPlace::Welded { tree: tree + trees, link },
                p @ (JointPlace::Loop | JointPlace::Broken) => p,
            };
            kn_articulation::JointEntry { parent: body(j.parent), child: body(j.child), place, ..j.clone() }
        }));
        self.couplings.extend(other.couplings.iter().map(|c| {
            let mut c = c.clone();
            for term in &mut c.terms {
                term.0 += joints;
            }
            c
        }));
        let before = self.externals.len();
        self.externals.extend(other.externals.iter().map(|e| {
            let mut e = *e;
            e.partner = e.partner.map(|p| p + before);
            e.coulomb = e.coulomb.map(|c| kn_articulation::Coulomb { normal: c.normal + before, ..c });
            for side in e.sides.iter_mut().flatten() {
                match side {
                    kn_articulation::ExternalSide::Body { body: b, .. } => *b = body(*b),
                    kn_articulation::ExternalSide::Dof { joint, .. } => *joint += joints,
                }
            }
            e
        }));
        self.ropes.extend(other.ropes.iter().map(|r| {
            let mut r = r.clone();
            for node in &mut r.nodes {
                node.body = body(node.body);
            }
            r
        }));
        self.rope_nodes.made.extend(other.rope_nodes.made.iter().map(|&b| body(b)));
        self.rope_nodes.made.sort_unstable();
        self.rope_nodes.parked.extend(other.rope_nodes.parked.iter().map(|&b| body(b)));
        let pairs = |mine: &mut Vec<(usize, usize)>, theirs: &[(usize, usize)]| {
            mine.extend(theirs.iter().map(|&(a, b)| (body(a).min(body(b)), body(a).max(body(b)))));
            mine.sort_unstable();
            mine.dedup();
        };
        pairs(&mut self.jointed, &other.jointed);
        pairs(&mut self.ignored, &other.ignored);
        pairs(&mut self.parting, &other.parting);
        self.pushes.extend(other.pushes.iter().map(|&(b, at, f)| (body(b), at, f)));
        self.deferred_breaks.extend(other.deferred_breaks.iter().map(|&(u, j)| (u, j + joints)));
        self.reloads.extend(other.reloads.iter().map(|r| r.shifted(trees)));
        self.unmerged.extend(other.unmerged.iter().map(|t| t + trees));
        self.unmerged.sort_unstable();
        self.payloads.extend(other.payloads.iter().map(|(&b, &p)| (body(b), p)));
        self.shifted.extend(other.shifted.iter().map(|(&b, &p)| (body(b), p)));
        self.added.extend(other.added.iter().map(|(&b, &a)| (body(b), a)));
        self.yielding.extend(other.yielding.iter().map(|(&j, &y)| (j + joints, y)));
        self.folding.extend(other.folding.iter().map(|(&j, &c)| (j + joints, c)));
        self.bearings.extend(other.bearings.iter().map(|(&j, &r)| (j + joints, r)));
        self.ball_stops.extend(other.ball_stops.iter().map(|(&j, s)| (j + joints, s.shifted(before))));
        self.damping.extend(other.damping.iter().map(|(&b, &a)| (body(b), a)));
        self.damped.extend(other.damped.iter().map(|(&b, &a)| (body(b), a)));
        self.stood.extend(other.stood.iter().map(|(&b, &l)| (body(b), l)));
        self.locks.extend(other.locks.iter().map(|(&j, l)| (j + joints, l.clone().after(joints))));
        self.has_riders |= other.has_riders;
    }

    /// The counts and schedules: tallies added, what a step rebuilds dropped.
    fn take_counts(&mut self, other: &Self, trees: usize) {
        let complete = self.trees_counted == trees;
        self.awake_links += other.awake_links;
        if complete {
            self.trees_counted = trees + other.trees_counted;
        }
        self.substeps_now = self.substeps_now.max(other.substeps_now);
        self.faults += other.faults;
        self.unsettled += other.unsettled;
        self.refused += other.refused;
        self.escape_pending |= other.escape_pending;
        self.contacts_unread |= other.contacts_unread;
        self.sleep_unsearched |= other.sleep_unsearched;
        self.since_detect = self.since_detect.max(other.since_detect);
        self.reload_due = match (self.reload_due, other.reload_due) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        self.lone = kn_constraint::Lone::default();
        self.active = super::active::Active::default();
        self.planned = None;
        self.loop_shares = None;
        self.apart = None;
        self.edits += 1;
    }
}
