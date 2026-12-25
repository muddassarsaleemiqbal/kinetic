//! A machine's parts taken out of the world for a while, others standing in for them, and put back (`lod.md` §4,
//! `lod-mechanical.md` §5.2 item 3): a far vehicle's suspension arms, whose work a slide on each wheel does until it is
//! near again.
//!
//! What is taken out keeps its places in the world's lists, so every id it had names it again once it is back, and the
//! bodies that stay (the frame, the wheels) are never replaced: whatever drives them, stands on them or looks at them
//! goes on. What the parts weighed is stood in for by loads on the bodies that stay, beside anything those carry
//! themselves ([`World::set_body_payload`]).
//!
//! **The machine's motion is kept.** Whole or reduced, its linear and angular momentum about every point are the same
//! before and after, to rounding: each tree takes the motion its joints allow closest to its links' momenta
//! (`Tree::take_momenta`), the difference the exchange made given to its root. The kinetic energy the parts had in
//! motions the stand-ins cannot make is the caller's to write down ([`Swapped::energy`]).

use kn_articulation::{ExternalSide, JointDesc, JointEntry, JointPlace, Load, Tree};
use kn_body::{Place, Pose, Sv};
use kn_math::{DMat3, DVec3};
use kn_units::Joules;

use super::given::Given;
use super::{BodyId, JointId, Payload, World};

/// A joint that stands in for the parts between two bodies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StandIn {
    /// The body it hangs from.
    pub parent: BodyId,
    /// The body that hangs: one that hung from a part taken out.
    pub child: BodyId,
    /// The joint, its frames meeting as the bodies stand.
    pub desc: JointDesc,
}

/// Where a body stands as its machine is made whole again, and how it moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    /// A part put back, or a body its machine kept, moved with all that hangs from it.
    pub body: BodyId,
    /// Its pose.
    pub pose: Pose,
    /// Its centre's velocity, m/s.
    pub velocity: DVec3,
    /// Its spin, rad/s.
    pub spin: DVec3,
}

/// Why parts could not be taken out or put back.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SwapError {
    /// A body is not a moving one of this world, is named twice, or is both taken out and kept.
    NoSuchBody,
    /// A part holds a rope or an external row, or one of its joints is a term of a coupling or of a row.
    InUse,
    /// A stand-in's child does not hang from a part taken out, its frames do not meet, or it stands on another's child.
    BadStandIn,
    /// A load is not valid ([`Payload`]), or takes more off a body than it weighs.
    BadLoad,
    /// A part's place was not given, or the joints do not close where the parts were put.
    BadPlace,
}

/// Parts taken out of a world ([`World::swap_out`]), to be given back to it ([`World::swap_back`]).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Swapped {
    /// Each part's body, mass and principal inertia.
    parts: Vec<(usize, f64, DVec3)>,
    /// Their joints as they were and what each was given besides (`given.rs`), in the order they hung, those that closed
    /// loops last.
    joints: Vec<(usize, JointEntry, Given)>,
    /// The joints standing in for them.
    stands: Vec<usize>,
    /// The bodies carrying their weight.
    loaded: Vec<usize>,
    /// The kinetic energy the exchange took, J.
    lost: f64,
}

impl Swapped {
    /// The kinetic energy the exchange took from the machine: what its parts had in motions of their own.
    #[must_use]
    pub fn energy(&self) -> Joules {
        Joules::new(self.lost)
    }
}

/// A machine's momentum about the world's origin (none for one that hangs from the world) and its kinetic energy.
struct Motion {
    momentum: Option<Sv>,
    energy: f64,
}

impl World {
    /// Takes `parts` out of the world, `loads` on the bodies that stay weighing for them and `stand_ins` joining what
    /// they joined. A load of less than nothing, at a body's own centre, takes that off its mass. Returns what [`World::swap_back`] needs, and the stand-ins' joints. The machine's momentum is kept
    /// (module documentation). Until they are back the parts' ids, and their joints', read as a removed body's do.
    ///
    /// # Errors
    ///
    /// [`SwapError`]; nothing has changed.
    pub fn swap_out(
        &mut self,
        parts: &[BodyId],
        loads: &[(BodyId, Payload)],
        stand_ins: &[StandIn],
    ) -> Result<(Swapped, Vec<JointId>), SwapError> {
        let out: Vec<usize> = parts.iter().map(|&b| self.at(b)).collect();
        self.may_swap(&out, loads, stand_ins)?;
        let bodies = self.machine_of(&out);
        let before = self.motion_of(&bodies);
        for &b in &out {
            self.explode_of(b);
        }
        let joints = self.joints_of(&out);
        for &(j, ..) in &joints {
            self.break_joint(j);
        }
        let parts = out.iter().map(|&b| self.take_out(b)).collect();
        let kept: Vec<usize> = bodies.into_iter().filter(|b| !out.contains(b)).collect();
        let mut loaded = Vec::new();
        for (body, load) in loads {
            let b = self.at(*body);
            self.stood.insert(b, Load { mass: load.mass.value(), centre: load.centre, inertia: load.inertia });
            self.explode_of(b);
            loaded.push(b);
        }
        let mut stands = Vec::new();
        for s in stand_ins {
            // Checked before anything moved: it joins.
            if let Ok(j) = self.join(self.at(s.parent), self.at(s.child), &s.desc) {
                stands.push(j);
            }
        }
        let after = self.settle_motion(&kept, &before);
        let ids = stands.iter().map(|&j| self.joint_id(j)).collect();
        Ok((Swapped { parts, joints, stands, loaded, lost: before.energy - after }, ids))
    }

    /// Puts back the parts [`World::swap_out`] took, each where `placed` has it, with their joints and what those
    /// carried, and takes away what stood in for them. `placed` may also move a body that was kept, with all that
    /// hangs from it: a wheel's carrier onto its linkage's own path. The machine's momentum is kept. Returns the
    /// kinetic energy the exchange took from it (less than zero for what it gave).
    ///
    /// # Errors
    ///
    /// [`SwapError`], and `swapped` back with it; nothing has changed.
    pub fn swap_back(&mut self, swapped: Swapped, placed: &[Placed]) -> Result<Joules, (SwapError, Swapped)> {
        if let Err(e) = self.may_return(&swapped, placed) {
            return Err((e, swapped));
        }
        let kept: Vec<usize> = placed.iter().map(|p| self.at(p.body)).collect();
        let mut bodies = self.machine_of(&kept);
        let before = self.motion_of(&bodies);
        for &j in &swapped.stands {
            self.break_joint(j);
            self.free_joint(j);
        }
        for b in &swapped.loaded {
            self.stood.remove(b);
            self.explode_of(*b);
        }
        for p in placed {
            let b = self.at(p.body);
            match swapped.parts.iter().find(|part| part.0 == b) {
                Some(&(_, mass, inertia)) => {
                    let mut own = Tree::single(b, p.pose, mass, inertia, p.spin, p.velocity);
                    // The water it moves and its drag, which stayed its own while it was out.
                    if let Some(l) = own.links.first_mut() {
                        l.added = self.added.get(&b).copied().unwrap_or(l.added);
                        l.damping = self.damping.get(&b).copied().unwrap_or(l.damping);
                    }
                    let tree = self.put_tree(own);
                    self.reindex(tree);
                    bodies.push(b);
                }
                None => self.place(b, p),
            }
        }
        let (loops, trees): (Vec<_>, Vec<_>) =
            swapped.joints.into_iter().partition(|(_, e, _)| e.place == JointPlace::Loop);
        for (j, e, given) in trees.into_iter().chain(loops) {
            self.tie_back(j, e);
            self.give_again(j, given);
        }
        let after = self.settle_motion(&bodies, &before);
        Ok(Joules::new(before.energy - after))
    }

    /// Whether parts can be taken out so.
    fn may_swap(&self, out: &[usize], loads: &[(BodyId, Payload)], stand_ins: &[StandIn]) -> Result<(), SwapError> {
        let moves = |b: usize| matches!(self.bodies.get(b).map(|e| e.place), Some(Place::Link { .. }));
        let stays = |b: BodyId| moves(self.at(b)) && !out.contains(&self.at(b));
        let twice = out.iter().enumerate().any(|(i, b)| out.iter().skip(i + 1).any(|c| c == b));
        if twice
            || out.is_empty()
            || !out.iter().all(|&b| moves(b))
            || !loads.iter().all(|l| stays(l.0))
            || !stand_ins.iter().all(|s| stays(s.parent) && stays(s.child))
        {
            return Err(SwapError::NoSuchBody);
        }
        if out.iter().any(|&b| self.in_use(b)) {
            return Err(SwapError::InUse);
        }
        if !loads.iter().all(|(b, l)| self.stands_for(self.at(*b), l)) {
            return Err(SwapError::BadLoad);
        }
        for (i, s) in stand_ins.iter().enumerate() {
            let (parent, child) = (self.at(s.parent), self.at(s.child));
            let again = stand_ins.iter().skip(i + 1).any(|t| t.child == s.child);
            if again || !self.hangs_from(child, out) || !self.frames_meet(parent, child, &s.desc) {
                return Err(SwapError::BadStandIn);
            }
        }
        Ok(())
    }

    /// Whether a body can carry `load` for the parts: a real one, or some of its own mass off it at its own centre, for
    /// one that moves less of itself in its stand-in's way than it did in its parts'.
    fn stands_for(&self, b: usize, load: &Payload) -> bool {
        let mass = load.mass.value();
        let lightened = self.link_mass(b).unwrap_or(0.0) + mass;
        load.is_valid()
            || (load.centre == DVec3::ZERO
                && load.inertia == DMat3::ZERO
                && mass.is_finite()
                && lightened > 0.05 * -mass)
    }

    /// Whether the parts can be put back so.
    fn may_return(&self, swapped: &Swapped, placed: &[Placed]) -> Result<(), SwapError> {
        let at = |b: usize| placed.iter().find(|p| self.at(p.body) == b);
        let fine = |p: &Placed| {
            p.pose.position.is_finite() && p.pose.rotation.is_finite() && p.velocity.is_finite() && p.spin.is_finite()
        };
        if !placed.iter().all(fine) || !swapped.parts.iter().all(|p| at(p.0).is_some()) {
            return Err(SwapError::BadPlace);
        }
        let there = |b: usize| self.bodies.get(b).is_some_and(|e| e.place != Place::Removed);
        let part = |b: usize| swapped.parts.iter().any(|p| p.0 == b);
        let ends = swapped.joints.iter().flat_map(|(_, e, _)| [e.parent, e.child]);
        if ends.chain(swapped.loaded.iter().copied()).any(|b| !part(b) && !there(b)) {
            return Err(SwapError::NoSuchBody);
        }
        let pose = |b: usize| at(b).map_or_else(|| self.pose_of(b), |p| p.pose);
        let meets = |e: &JointEntry| super::topology::meet(&pose(e.parent), &pose(e.child), &e.desc);
        if swapped.joints.iter().all(|(_, e, _)| meets(e)) { Ok(()) } else { Err(SwapError::BadPlace) }
    }

    /// Whether a rope, an external row or a coupling holds a body or one of its joints.
    fn in_use(&self, b: usize) -> bool {
        let on = |j: usize| self.joints.get(j).is_some_and(|e| e.parent == b || e.child == b);
        let row = |s: &ExternalSide| match *s {
            ExternalSide::Body { body, .. } => body == b,
            ExternalSide::Dof { joint, .. } => on(joint),
        };
        self.ropes.iter().any(|r| r.touches(b))
            || self.externals.iter().any(|e| e.sides.iter().flatten().any(row))
            || self.couplings.iter().any(|c| c.terms.iter().any(|&(j, _)| on(j)))
    }

    /// Whether a body hangs in its tree from one of `parts`, by a joint of its own.
    fn hangs_from(&self, body: usize, parts: &[usize]) -> bool {
        self.joints.iter().any(|e| {
            e.child == body
                && matches!(e.place, JointPlace::Tree { .. } | JointPlace::Welded { .. })
                && parts.contains(&e.parent)
        })
    }

    /// Every body on the trees `bodies` are on.
    fn machine_of(&self, bodies: &[usize]) -> Vec<usize> {
        let mut trees: Vec<usize> = bodies.iter().filter_map(|&b| self.tree_of(b)).collect();
        trees.sort_unstable();
        trees.dedup();
        (0..self.bodies.len()).filter(|&b| self.tree_of(b).is_some_and(|t| trees.binary_search(&t).is_ok())).collect()
    }

    /// The trees `bodies` are on, each merged as the next step will have it.
    fn merged_trees(&mut self, bodies: &[usize]) -> Vec<usize> {
        let mut trees: Vec<usize> = bodies.iter().filter_map(|&b| self.tree_of(b)).collect();
        trees.sort_unstable();
        trees.dedup();
        for &t in &trees {
            self.merge(t);
        }
        trees
    }

    /// The momentum and energy of the trees `bodies` are on.
    fn motion_of(&mut self, bodies: &[usize]) -> Motion {
        let trees = self.merged_trees(bodies);
        let mut out = Motion { momentum: Some(Sv::ZERO), energy: 0.0 };
        for t in trees.iter().filter_map(|&t| self.trees.get(t)) {
            out.energy += t.kinetic_energy();
            out.momentum = out.momentum.filter(|_| t.is_free()).map(|sum| {
                t.links.iter().fold(sum, |sum, l| {
                    let p = l.momentum();
                    sum + Sv::new(p.ang + l.dyn_.at.cross(p.lin), p.lin)
                })
            });
        }
        out
    }

    /// Gives the trees `bodies` are on, the first body's its share, the motion that has the momentum of `before`;
    /// returns their kinetic energy then.
    fn settle_motion(&mut self, bodies: &[usize], before: &Motion) -> f64 {
        let now = self.motion_of(bodies);
        let lack = before.momentum.zip(now.momentum).map(|(a, b)| a - b);
        if let (Some(lack), Some(tree)) = (lack, bodies.first().and_then(|&b| self.tree_of(b)))
            && let Some(t) = self.trees.get_mut(tree)
        {
            let mut momenta: Vec<Sv> = t.links.iter().map(kn_articulation::Link::momentum).collect();
            if let (Some(root), Some(l)) = (momenta.first_mut(), t.links.first()) {
                *root += Sv::new(lack.ang - l.dyn_.at.cross(lack.lin), lack.lin);
            }
            t.take_momenta(&self.statics, &momenta);
        }
        self.lone.resident = false;
        self.edits += 1;
        self.active.mass_edits += 1;
        self.motion_of(bodies).energy
    }

    /// The unbroken joints of `parts`, unlocked, with what they were given: those of the trees in the order they hang, then those closing loops.
    fn joints_of(&mut self, parts: &[usize]) -> Vec<(usize, JointEntry, Given)> {
        let of: Vec<usize> = (0..self.joints.len())
            .filter(|&j| {
                self.joints.get(j).is_some_and(|e| {
                    e.place != JointPlace::Broken && (parts.contains(&e.parent) || parts.contains(&e.child))
                })
            })
            .collect();
        for &j in &of {
            self.unlock_joint(self.joint_id(j));
        }
        for &b in parts {
            self.explode_of(b);
        }
        let mut out: Vec<(usize, JointEntry, Given)> =
            of.into_iter().filter_map(|j| Some((j, self.joints.get(j)?.clone(), self.given_to(j)))).collect();
        out.sort_by_key(|(j, e, _)| match e.place {
            JointPlace::Tree { tree, link } | JointPlace::Welded { tree, link } => (0, tree, link, *j),
            JointPlace::Loop | JointPlace::Broken => (1, 0, 0, *j),
        });
        out
    }

    /// Takes a body out, its joints broken: its mass and inertia, for its return. Its place stays its own.
    fn take_out(&mut self, b: usize) -> (usize, f64, DVec3) {
        let place = self.bodies.get(b).map_or(Place::Removed, |e| e.place);
        let mut own = (b, 0.0, DVec3::ZERO);
        if let Place::Link { tree, link } = place
            && let Some(t) = self.trees.get_mut(tree)
        {
            if let Some(l) = t.links.get(link) {
                own = (b, l.mass, l.inertia);
            }
            t.links.clear();
            t.asleep = true;
            self.free_tree(tree);
        }
        self.wake_touching(b);
        self.contacts.retain(|x, y| x != b && y != b);
        if let Some(e) = self.bodies.get_mut(b) {
            e.place = Place::Removed;
        }
        own
    }

    /// Moves a body kept, with all that hangs from it, where it was `placed`: the root of a tree of its own now.
    fn place(&mut self, b: usize, placed: &Placed) {
        let Some(t) = self.tree_of(b).and_then(|t| self.trees.get_mut(t)) else { return };
        if !t.is_free() || t.links.first().is_none_or(|l| l.body != b) {
            return;
        }
        if let Some(root) = t.links.first_mut() {
            root.pose = placed.pose;
        }
        (t.root_w, t.root_v) = (placed.spin, placed.velocity);
        t.forward_kinematics(&self.statics);
        t.sync_velocities(&self.statics);
    }

    /// Joins two bodies again by joint `j` as `was` has it, its drive the last it was given.
    fn tie_back(&mut self, j: usize, was: JointEntry) {
        let (drive, drive_damping) = self.joints.get(j).map_or((0.0, 0.0), |e| (e.drive, e.drive_damping));
        self.explode_of(was.parent);
        self.explode_of(was.child);
        let hangs = self.tree_of(was.child).filter(|&t| {
            was.place != JointPlace::Loop
                && self.tree_of(was.parent) != Some(t)
                && self
                    .trees
                    .get(t)
                    .is_some_and(|t| t.is_free() && t.links.first().is_some_and(|l| l.body == was.child))
        });
        let (parent, desc) = (was.parent, was.desc);
        let pair = (was.parent.min(was.child), was.parent.max(was.child));
        let entry = JointEntry {
            place: JointPlace::Loop,
            lambda: [0.0; 6],
            lambda_step: 0.0,
            before: [0.0; 6],
            drive,
            drive_damping,
            ..was
        };
        if let Some(e) = self.joints.get_mut(j) {
            *e = entry;
        }
        if let Some(tree) = hangs {
            let place = self.graft(parent, tree, j, &desc);
            if let Some(e) = self.joints.get_mut(j) {
                e.place = place;
            }
        }
        if let Err(at) = self.jointed.binary_search(&pair) {
            self.jointed.insert(at, pair);
        }
        self.contacts.retain(|a, b| (a, b) != pair);
        self.wake_joint(j);
    }
}
