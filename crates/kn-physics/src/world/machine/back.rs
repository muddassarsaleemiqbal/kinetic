//! What goes to the machine solver as a step begins, and what comes back as it ends.

use super::{
    BodyState, Built, DVec3, Island, JointLoad, JointPlace, JointPos, Parent, Seat, Seats, World, coordinate, rows,
};
use kn_articulation::Tree;
use kn_body::{Pose, Sv};
use rayon::prelude::*;

/// The trees worth a thread's while, their places read back.
const TREES: usize = 64;

impl Seats {
    /// World body `body`'s seat, if it moves.
    pub(super) fn seat(&self, body: usize) -> Option<Seat> {
        self.body.get(body).copied().flatten()
    }

    /// Joint `joint`'s machine and its joint there.
    pub(super) fn joint(&self, joint: usize) -> Option<(usize, usize)> {
        self.joint.get(joint).copied().flatten()
    }
}

impl Built {
    /// How world body `body` stands as one of the machine `island`'s.
    fn state(&self, island: usize, body: usize) -> Option<BodyState> {
        let of = |island: usize, at: usize| self.islands.get(island).map(|i| i.solver.body_state(at));
        match self.seats.seat(body) {
            Some(s) => of(s.island, s.body),
            None => of(island, self.islands.get(island)?.still.iter().find(|s| s.0 == body)?.1),
        }
    }
}

impl World {
    /// Puts every part of `built` where its tree has it, with the forces, drives, friction and rows of the coming step.
    pub(super) fn lend(&self, built: &mut Island, seats: &Seats) {
        for part in &mut built.bodies {
            let Some(l) = self.trees.get(part.tree).and_then(|t| t.links.get(part.link)) else { continue };
            if part.mass != l.mass || part.inertia != l.inertia {
                (part.mass, part.inertia) = (l.mass, l.inertia);
                built.solver.set_mass(part.body, l.mass, l.inertia);
            }
            // The solver's speeds are those its bodies went by over the step, half way between its two ends (`½ h ω² r` off the tree's
            // for a part that swings, and that is half of what holds it to its circle). So it goes on from its own unless the world has
            // moved the part, or changed how it moves, since.
            if part.told != Some((l.pose, l.v)) {
                let (velocity, spin) = (l.v.lin, l.v.ang);
                let state = BodyState { at: l.pose.position, turn: l.pose.rotation, velocity, spin };
                built.solver.put_body(part.body, &state);
            }
            if l.force != DVec3::ZERO {
                built.solver.apply_force(part.body, l.force, l.pose.position);
            }
            if l.torque != DVec3::ZERO {
                built.solver.apply_moment(part.body, l.torque);
            }
            for r in l.riders.iter().filter(|r| r.force != DVec3::ZERO || r.torque != DVec3::ZERO) {
                built.solver.apply_force(part.body, r.force, l.pose.transform_point(r.offset.position));
                built.solver.apply_moment(part.body, r.torque);
            }
        }
        for &(j, k) in &built.joints {
            let Some(j) = self.joints.get(j) else { continue };
            built.solver.set_drive(k, j.drive, j.drive_damping);
            let friction = match j.desc.kind {
                kn_articulation::JointKind::Slider { .. } => j.desc.friction.force.value(),
                _ => j.desc.friction.torque.value(),
            };
            if built.solver.joint_friction(k).is_some_and(|f| f != friction) {
                built.solver.set_joint_friction(k, friction);
            }
            if let JointPlace::Tree { tree, link } = j.place
                && let Some(q) = self.trees.get(tree).and_then(|t| t.links.get(link)).and_then(coordinate)
            {
                built.solver.put_joint(k, q);
            }
        }
        self.lend_rows(built, seats, built.solver.step_length());
    }

    /// Takes every part's place and speed, joint's load and row's impulse over a step of `h` back into the world. `false` where the motion of
    /// some tree could not be followed (a force past all numbers): it stops where it was and is counted ([`World::faults`]), and
    /// the solvers are no more use.
    pub(super) fn take_back(&mut self, built: &mut Built, h: f64) -> bool {
        let lost = self.stop_lost(built);
        self.take_motion(built, &lost);
        if !lost.is_empty() {
            return false;
        }
        self.take_loads(built, h);
        for part in built.islands.iter_mut().flat_map(|i| &mut i.bodies) {
            part.told = self.trees.get(part.tree).and_then(|t| t.links.get(part.link)).map(|l| (l.pose, l.v));
        }
        true
    }

    /// Stops every tree with a part its solver gives no finite place or speed; which.
    fn stop_lost(&mut self, built: &Built) -> Vec<usize> {
        let whole =
            |s: &BodyState| s.at.is_finite() && s.turn.is_finite() && s.velocity.is_finite() && s.spin.is_finite();
        let gone = |i: &Island| {
            i.bodies.iter().filter(|p| !whole(&i.solver.body_state(p.body))).map(|p| p.tree).collect::<Vec<_>>()
        };
        let mut lost: Vec<usize> = built.islands.iter().filter(|i| !i.solver.whole()).flat_map(gone).collect();
        lost.dedup();
        for &t in &lost {
            self.faults += 1;
            let Some(tree) = self.trees.get_mut(t) else { continue };
            (tree.root_v, tree.root_w) = (DVec3::ZERO, DVec3::ZERO);
            for l in &mut tree.links {
                l.qd = DVec3::ZERO;
            }
            tree.sync_velocities(&self.statics);
        }
        lost
    }

    /// The trees' places and speeds.
    fn take_motion(&mut self, built: &Built, lost: &[usize]) {
        let joints = &self.joints;
        let statics = &self.statics;
        let trees = self.trees.par_iter_mut().with_min_len(TREES).zip(&built.seats.tree).enumerate();
        trees.for_each(|(ti, (tree, &island))| {
            let Some(island) = island.filter(|_| !(tree.links.is_empty() || lost.contains(&ti))) else { return };
            let Some(solver) = built.islands.get(island).map(|i| &i.solver) else { return };
            let state = |body: usize| built.state(island, body);
            if let Some(s) = tree.links.first().filter(|l| l.parent == Parent::Free).and_then(|l| state(l.body)) {
                (tree.root_v, tree.root_w) = (s.velocity, s.spin);
                if let Some(root) = tree.links.first_mut() {
                    root.pose = Pose::new(s.at, s.turn);
                }
            }
            for l in &mut tree.links {
                let Some((ji, desc)) = l.joint else { continue };
                let Some((_, k)) = built.seats.joint(ji) else { continue };
                let (q, qd) = solver.joint_motion(k);
                match &mut l.q {
                    JointPos::Angle(at) | JointPos::Travel(at) => {
                        *at = q;
                        l.qd = DVec3::X * qd;
                    }
                    JointPos::Rot(turn) => {
                        let parent = joints.get(ji).and_then(|j| state(j.parent));
                        if let Some((a, b)) = parent.zip(state(l.body)) {
                            let from = a.turn * desc.frame_parent;
                            *turn = (from.inverse() * b.turn * desc.frame_child).normalize();
                            l.qd = b.spin - a.spin;
                        }
                    }
                    _ => {}
                }
            }
            for l in &mut tree.links {
                l.dyn_.a = l.v;
            }
            tree.forward_kinematics(statics);
            tree.sync_velocities(statics);
            let went = |l: &kn_articulation::Link| state(l.body).map_or(l.v, |s| Sv::new(s.spin, s.velocity));
            if apart(tree, went) {
                let momenta: Vec<Sv> =
                    tree.links.iter().map(|l| l.central_inertia(l.pose.rotation).mul_motion(went(l))).collect();
                // Its passes use the store the step's first speeds are kept in for the welds.
                let was: Vec<Sv> = tree.links.iter().map(|l| l.dyn_.a).collect();
                tree.take_momenta(statics, &momenta);
                for (l, a) in tree.links.iter_mut().zip(was) {
                    l.dyn_.a = a;
                }
            }
        });
    }

    /// The joints', couplings', rows', contacts' and welds' loads over a step of `h`.
    fn take_loads(&mut self, built: &Built, h: f64) {
        for (ji, j) in self.joints.iter_mut().enumerate() {
            let Some((island, k)) = built.seats.joint(ji) else { continue };
            let Some(r) = built.islands.get(island).and_then(|i| i.solver.joint_reaction(k)) else { continue };
            let Some(child) = built.state(island, j.child) else { continue };
            let seat = built.seats.seat(j.child).map_or(kn_math::DQuat::IDENTITY, |s| s.on.rotation);
            let inv = (child.turn * seat * j.desc.frame_child).inverse();
            j.load = JointLoad { force: inv * r.force, moment: inv * r.moment };
            if j.place == JointPlace::Loop {
                // What the other solver would start a loop's rows from.
                let [x, y, z] = (r.force * h).to_array();
                (j.lambda, j.lambda_step, j.let_go) = ([x, y, z, 0.0, 0.0, 0.0], h, 0.0);
                j.before = [r.force.x, r.force.y, r.force.z, 0.0, 0.0, 0.0];
            }
        }
        for island in &built.islands {
            for (k, &ci) in island.couplings.iter().enumerate() {
                if let Some(c) = self.couplings.get_mut(ci) {
                    c.load = island.solver.coupling_effort(k);
                    c.lambda = c.load * h;
                }
            }
        }
        for (e, &(island, i)) in self.externals.iter_mut().zip(&built.seats.row) {
            if let Some(island) = built.islands.get(island) {
                rows::keep(e, island.solver.external(i), h);
            }
        }
        self.keep_touches(built);
        if self.has_riders {
            self.read_welds(h);
        }
    }

    /// The end of a step the machine solver took: the forces put on it spent, its pins' friction by their load, and what
    /// is past its strength broken.
    pub(crate) fn machine_finish(&mut self) {
        for l in self.trees.iter_mut().flat_map(|t| &mut t.links) {
            (l.force, l.torque) = (DVec3::ZERO, DVec3::ZERO);
            for r in &mut l.riders {
                (r.force, r.torque) = (DVec3::ZERO, DVec3::ZERO);
            }
        }
        self.update_anchors();
        self.rub_bearings();
        self.break_members();
    }
}

/// How far the links' speeds may be from the solver's, as a share of the tree's motion about its own middle, both as energies.
const APART: f64 = 1e-9;

/// Whether the tree by its joints' rates moves otherwise than the solver's bodies `went`. Those are each their own, joined to the
/// step's order: a link that turns fast leaves its neighbour a speed of `½ h ω² r` along it, and by the rates alone all of that falls on
/// the links out from the root. A 0.3 g box on a chain's end at 280 rad/s set the 1.2 kg behind it going at 12 m/s. The tree is then
/// given the motion closest to theirs that its joints allow, in its own masses' measure ([`Tree::take_momenta`]).
fn apart(tree: &Tree, went: impl Fn(&kn_articulation::Link) -> Sv) -> bool {
    let (mut mass, mut along, mut own, mut off) = (0.0, DVec3::ZERO, 0.0, 0.0);
    for l in &tree.links {
        let to = went(l);
        let (dv, dw) = (l.v.lin - to.lin, l.v.ang - to.ang);
        let most = l.inertia.max_element();
        mass += l.mass;
        along += to.lin * l.mass;
        own += l.mass * to.lin.length_squared() + most * to.ang.length_squared();
        off += l.mass * dv.length_squared() + most * dw.length_squared();
    }
    mass > 0.0 && off > APART * (own - along.length_squared() / mass)
}
