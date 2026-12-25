//! Changing a body while the world runs, and reading every load on it: what a rigid group of welded parts needs
//! when a part is deleted or breaks off (its body's mass changes, a body goes), and to find its welds' loads from
//! its supports' reactions (`kn-structure`'s frame).

use kn_body::{Film, Place};
use kn_geom::Skin;
use kn_math::DVec3;
use kn_units::MetersPerSecond;

use super::{BodyId, ExternalRowId, World};
use crate::MassProperties;
use kn_articulation::{ExternalEntry, ExternalSide, JointPlace};

/// A load on a body, world frame: a force through a point and a moment (N, N·m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyLoad {
    /// The point the force acts through.
    pub at: DVec3,
    /// The force.
    pub force: DVec3,
    /// The moment besides the force's.
    pub moment: DVec3,
}

/// How many of a body's loads came from what, in the order they are read: its joints' first, then its contacts', then
/// its external rows'.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LoadCount {
    /// Joints' loads.
    pub joints: usize,
    /// Contacts' loads.
    pub contacts: usize,
    /// External rows' loads.
    pub rows: usize,
}

impl World {
    /// A moving body's own mass, and its principal inertia along its local axes: `None` for a fixed or removed body. For
    /// one cut to another shape ([`World::reshape`]), all of its mass, and its moments about its centre of mass along
    /// those axes.
    #[must_use]
    pub fn mass(&self, body: BodyId) -> Option<MassProperties> {
        let bi = self.at(body);
        let own = self.body_export(bi);
        let (mut mass, mut inertia) = (own.mass, own.inertia);
        if let Some(rest) = self.shifted.get(&bi) {
            let whole = mass + rest.mass;
            // Two masses about their common centre, `m₁ m₂ / (m₁ + m₂)` at the distance between them.
            let apart = kn_body::steiner(rest.centre) * (mass * rest.mass / whole) + rest.inertia;
            mass = whole;
            inertia += DVec3::new(apart.x_axis.x, apart.y_axis.y, apart.z_axis.z);
        }
        (!own.fixed).then(|| MassProperties {
            mass: kn_units::Kilograms::new(mass),
            inertia: inertia.to_array().map(kn_units::KilogramMetersSquared::new),
            volume: own.shape.volume(),
        })
    }

    /// Gives a dynamic body a new mass and principal inertia along its local axes, keeping its pose and motion,
    /// and wakes it (its equilibrium has changed): a rigid group that lost a part, a bucket being filled. A sleeping
    /// body's slow, small change (under 1 % of its mass a second, `reload.rs`) leaves it asleep, its group checked
    /// statically with the new load at each sleep cadence instead. Returns `false` for a static or removed body.
    pub fn set_mass(&mut self, body: BodyId, mass: MassProperties) -> bool {
        let bi = self.at(body);
        if self.set_mass_quietly(bi, &mass) {
            return true;
        }
        self.explode_of(bi);
        // The mass given is centred on the body's origin again (`reshape.rs`).
        self.shifted.remove(&bi);
        self.put_mass(bi, &mass)
    }

    /// Gives body `bi`, on a link of its own, its mass there.
    pub(super) fn put_mass(&mut self, bi: usize, mass: &MassProperties) -> bool {
        let Some(Place::Link { tree, link }) = self.bodies.get(bi).map(|b| b.place) else { return false };
        let Some(t) = self.trees.get_mut(tree) else { return false };
        t.asleep = false;
        t.still_time = 0.0;
        t.poked = true;
        let Some(l) = t.links.get_mut(link) else { return false };
        let [x, y, z] = mass.inertia.map(kn_units::KilogramMetersSquared::value);
        l.mass = mass.mass.value();
        l.inertia = DVec3::new(x, y, z);
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.active.mass_edits += 1;
        true
    }

    /// Gives a box a dented face to collide by, or with `None` its own back ([`Skin`]): its mass and motion stay, and it
    /// and whatever touched it wake, since what they stood on may be gone. `false`, and nothing changes, for a removed
    /// body, one that is no box, or a skin that leaves it.
    pub fn set_skin(&mut self, body: BodyId, skin: Option<Skin>) -> bool {
        let bi = self.at(body);
        let Some(b) = self.bodies.get_mut(bi).filter(|b| b.place != Place::Removed) else { return false };
        if !b.set_skin(skin) {
            return false;
        }
        self.contacts.stale(bi);
        self.wake_touching(bi);
        self.lone.resident = false;
        self.edits += 1;
        true
    }

    /// A body's dented face, if it has one.
    #[must_use]
    pub fn skin(&self, body: BodyId) -> Option<&Skin> {
        self.bodies.get(self.at(body))?.skin.as_deref()
    }

    /// Lays `film` on a body's surface: what touches it grips by it from the next step ([`kn_body::friction`]), and it and
    /// whatever touches it wake. The same film again changes nothing. `false`, and nothing changes, for a removed body or
    /// a share that is not from 0 to 1.
    pub fn set_film(&mut self, body: BodyId, film: Film) -> bool {
        let bi = self.at(body);
        let Some(b) = self.bodies.get_mut(bi).filter(|b| b.place != Place::Removed && film.is_valid()) else {
            return false;
        };
        if b.film == film {
            return true;
        }
        b.film = film;
        self.contacts.stale(bi);
        self.wake_touching(bi);
        self.lone.resident = false;
        self.edits += 1;
        true
    }

    /// What lies on a body's surface.
    #[must_use]
    pub fn film(&self, body: BodyId) -> Option<Film> {
        self.bodies.get(self.at(body)).filter(|b| b.place != Place::Removed).map(|b| b.film)
    }

    /// The fastest what overlaps a body is pushed out of it (3 m/s where neither has a speed of its own, the slower of the
    /// two where both have): a person a machine's part has caught is moved off it at a walk and not shot from it, the shove
    /// itself being the velocities' own. `None` gives the body the common one again. `false`, and nothing changes, for a
    /// body that is fixed or removed or a speed that is not over 0 and at most the common one.
    pub fn set_push_out(&mut self, body: BodyId, speed: Option<MetersPerSecond>) -> bool {
        let bi = self.at(body);
        let speed = speed.map(MetersPerSecond::value);
        let valid = speed.is_none_or(|v| v > 0.0 && v <= 3.0);
        let Some(b) = self.bodies.get_mut(bi).filter(|b| matches!(b.place, Place::Link { .. }) && valid) else {
            return false;
        };
        if b.push_out != speed {
            b.push_out = speed;
            self.lone.resident = false;
            self.edits += 1;
        }
        true
    }

    /// Wakes `body`'s tree and every one it touches.
    pub(super) fn wake_touching(&mut self, body: usize) {
        let touched: Vec<usize> = self
            .contacts
            .pairs()
            .iter()
            .filter_map(|p| match (p.a == body, p.b == body) {
                (true, false) => self.tree_of(p.b),
                (false, true) => self.tree_of(p.a),
                _ => None,
            })
            .chain(self.tree_of(body))
            .collect();
        for tree in touched {
            if let Some(t) = self.trees.get_mut(tree) {
                t.asleep = false;
                t.still_time = 0.0;
                t.poked = true;
            }
        }
    }

    /// Takes a body out of the world: its joints break (whatever hung from it falls free, keeping its motion), its
    /// contacts and external rows go, and it is simulated and touched no more. Its place is given to a body made
    /// later (`slots.rs`), its id to none. Returns `false` if it was already removed or never existed.
    pub fn remove_body(&mut self, body: BodyId) -> bool {
        let bi = self.at(body);
        if self.bodies.get(bi).is_none_or(|b| b.place == Place::Removed) {
            return false;
        }
        self.explode_of(bi);
        for j in 0..self.joints.len() {
            let touches =
                self.joints.get(j).is_some_and(|e| e.place != JointPlace::Broken && (e.parent == bi || e.child == bi));
            if touches {
                self.break_joint(j);
            }
        }
        // With its joints broken, a link is a free tree of its own: left empty, and its place given back below.
        let place = self.bodies.get(bi).map_or(Place::Removed, |b| b.place);
        if let Place::Link { tree, .. } = place
            && let Some(t) = self.trees.get_mut(tree)
        {
            t.links.clear();
            t.asleep = true;
        }
        if let Some(b) = self.bodies.get_mut(bi) {
            b.place = Place::Removed;
        }
        // Whatever it touched wakes: a sleeper resting on it lost its support with its contacts, and nothing awake
        // would touch it to wake it (round 13 review, finding 11: a box hung in the air over its removed floor).
        self.wake_touching(bi);
        self.contacts.retain(|a, b| a != bi && b != bi);
        for ri in 0..self.ropes.len() {
            if self.ropes.get(ri).is_some_and(|r| r.touches(bi)) {
                self.cut_rope(ri);
            }
        }
        self.free_body(bi, place);
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        true
    }

    /// Every load on `body` from the last step, world frame, into `out`: each unbroken joint's (the load it
    /// transmits into its child, and its opposite on its parent) at its anchor, each contact's push and friction where
    /// it touches, and each external row's force and moment on it where it acts (a tyre's road, a belly pan's ground);
    /// a row on a joint's coordinates is in that joint's own load. What [`World::apply_force`] put on it is the caller's to
    /// add. A sleeping body keeps no contacts, so its contacts' loads are not read: its loads
    /// are those it had when it fell asleep, and it has not moved since. Gives how many came from what, in that order.
    pub fn body_loads(&self, body: BodyId, out: &mut Vec<BodyLoad>) -> LoadCount {
        let bi = self.at(body);
        out.clear();
        for (j, e) in self.joints.iter().enumerate() {
            if e.parent == bi || e.child == bi {
                self.joint_load_on(j, body, out);
            }
        }
        let joints = out.len();
        self.each_pair_of(bi, |k| self.pair_loads_on(k, body, out));
        let contacts = out.len() - joints;
        for e in &self.externals {
            self.row_loads_on(e, bi, out);
        }
        LoadCount { joints, contacts, rows: out.len() - joints - contacts }
    }

    /// Which joints, contact pairs and external rows each body has, found once for many bodies'
    /// [`World::indexed_loads`]: a body's loads gathered from its own, not by a pass over every joint and pair of the world for each body (scene I's
    /// weld checks read a thousand bodies' a step, each a pass over its thousand joints).
    #[must_use]
    pub fn load_index(&self) -> LoadIndex {
        let n = self.bodies.len();
        let (mut joints, mut pairs) = (vec![Vec::new(); n], vec![Vec::new(); n]);
        for (j, e) in self.joints.iter().enumerate() {
            for b in [e.parent, e.child] {
                if let Some(list) = joints.get_mut(b)
                    && list.last() != Some(&j)
                {
                    list.push(j);
                }
            }
        }
        for (k, pair) in self.contacts.pairs().iter().enumerate() {
            for b in [pair.a, pair.b] {
                if let Some(list) = pairs.get_mut(b)
                    && list.last() != Some(&k)
                {
                    list.push(k);
                }
            }
        }
        let mut rows = vec![Vec::new(); n];
        for (k, e) in self.externals.iter().enumerate() {
            for side in e.sides.iter().flatten() {
                if let ExternalSide::Body { body, .. } = side
                    && let Some(list) = rows.get_mut(*body)
                    && list.last() != Some(&k)
                {
                    list.push(k);
                }
            }
        }
        LoadIndex { joints, pairs, rows, at: (self.steps, self.edits) }
    }

    /// [`World::body_loads`] through an index ([`World::load_index`]): the same loads in the same order. An index taken
    /// before a step or an edit no longer names the world's joints and pairs, so the loads are then found by passing
    /// over them all: through a stale index, a box lifted clear of the floor read the loads of another box set down
    /// in its pair's place (the round 19 review, risk 13).
    pub fn indexed_loads(&self, index: &LoadIndex, body: BodyId, out: &mut Vec<BodyLoad>) -> LoadCount {
        let bi = self.at(body);
        if index.at != (self.steps, self.edits) {
            return self.body_loads(body, out);
        }
        out.clear();
        for &j in index.joints.get(bi).into_iter().flatten() {
            self.joint_load_on(j, body, out);
        }
        let joints = out.len();
        for &k in index.pairs.get(bi).into_iter().flatten() {
            self.pair_loads_on(k, body, out);
        }
        let contacts = out.len() - joints;
        for e in index.rows.get(bi).into_iter().flatten().filter_map(|&k| self.externals.get(k)) {
            self.row_loads_on(e, bi, out);
        }
        LoadCount { joints, contacts, rows: out.len() - joints - contacts }
    }

    /// An external row's own loads on `body`, as [`World::body_loads`] reads them, added to `out`: a tyre's, to say where
    /// on the wheel they come in.
    pub fn row_loads(&self, row: ExternalRowId, body: BodyId, out: &mut Vec<BodyLoad>) {
        if let (Some(e), bi) = (self.externals.get(self.row_at(row)), self.at(body)) {
            self.row_loads_on(e, bi, out);
        }
    }

    /// Row `e`'s loads on the body at `bi`: its force and moment by each of its sides there, none while it holds
    /// nothing.
    fn row_loads_on(&self, e: &ExternalEntry, bi: usize, out: &mut Vec<BodyLoad>) {
        if e.load == 0.0 {
            return;
        }
        for side in e.sides.iter().flatten() {
            if let ExternalSide::Body { body, force, local, moment } = *side
                && body == bi
            {
                let at = self.pose_of(bi).transform_point(local);
                out.push(BodyLoad { at, force: force * e.load, moment: moment * e.load });
            }
        }
    }

    /// Joint `j`'s load on `body`, one of its two, unless it is broken.
    fn joint_load_on(&self, j: usize, body: BodyId, out: &mut Vec<BodyLoad>) {
        let bi = self.at(body);
        let Some(e) = self.joints.get(j) else { return };
        if e.place == JointPlace::Broken {
            return;
        }
        let Some(frame) = self.joint_frame(self.joint_id(j)) else { return };
        let sign = if e.child == bi { 1.0 } else { -1.0 };
        out.push(BodyLoad {
            at: frame.position,
            force: frame.rotation * e.load.force * sign,
            moment: frame.rotation * e.load.moment * sign,
        });
    }

    /// Contact pair `k`'s loads on `body`, one of its two: each point's push and friction where it touches.
    fn pair_loads_on(&self, k: usize, body: BodyId, out: &mut Vec<BodyLoad>) {
        let bi = self.at(body);
        let h = self.impulse_step;
        let Some(pair) = self.contacts.pairs().get(k) else { return };
        if h <= 0.0 {
            return;
        }
        let (sign, pose) = if pair.b == bi { (1.0, self.pose_of(pair.b)) } else { (-1.0, self.pose_of(pair.a)) };
        for p in self.contacts.points_of(pair) {
            let force = (p.normal * p.lambda_n + p.friction()) / h;
            let local = if sign > 0.0 { p.local_b } else { p.local_a };
            out.push(BodyLoad { at: pose.transform_point(local), force: force * sign, moment: DVec3::ZERO });
        }
    }
}

/// Each body's joints, contact pairs and external rows, by index, for gathering many bodies' loads
/// ([`World::load_index`]).
#[derive(Clone, Debug, Default)]
pub struct LoadIndex {
    joints: Vec<Vec<usize>>,
    pairs: Vec<Vec<usize>>,
    rows: Vec<Vec<usize>>,
    /// The world's steps and edits when it was taken.
    at: (u64, u64),
}
