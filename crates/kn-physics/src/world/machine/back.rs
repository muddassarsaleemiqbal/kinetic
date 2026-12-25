//! What goes to the machine solver as a step begins, and what comes back as it ends.

use super::{
    BodyState, Built, DVec3, Island, JointLoad, JointPlace, JointPos, Parent, Seat, Seats, World, coordinate, rows,
};
use kn_body::Pose;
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
            let (velocity, spin) = (l.v.lin, l.v.ang);
            let state = BodyState { at: l.pose.position, turn: l.pose.rotation, velocity, spin };
            built.solver.put_body(part.body, &state);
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

    /// Takes every part's place and speed, joint's load and row's impulse over a step of `h` back into the world.
    pub(super) fn take_back(&mut self, built: &Built, h: f64) {
        let joints = &self.joints;
        let statics = &self.statics;
        self.trees.par_iter_mut().with_min_len(TREES).zip(&built.seats.tree).for_each(|(tree, &island)| {
            let Some(island) = island.filter(|_| !tree.links.is_empty()) else { return };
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
        });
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
