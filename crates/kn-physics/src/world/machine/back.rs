//! What goes to the machine solver as a step begins, and what comes back as it ends.

use super::{
    BodyState, Built, DVec3, Island, JointLoad, JointPlace, JointPos, Parent, Part, Seat, Seats, Works, World,
    coordinate, rows,
};
use kn_articulation::Tree;
use kn_body::{Pose, Si, Sv};
use kn_implicit::{Given, Solver};
use kn_math::DMat3;
use rayon::prelude::*;

/// The trees worth a thread's while, their places read back.
const TREES: usize = 64;
/// The machines worth one's while, only looked at.
const MACHINES: usize = 64;
/// The joints or the rows worth one's while, their loads read back.
const LISTED: usize = 512;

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
        let of = |island: usize, at: usize| match &self.islands.get(island)?.works {
            Works::Whole(solver) => Some(solver.body_state(at)),
            Works::Axles(_) => None,
        };
        match self.seats.seat(body) {
            Some(s) => of(s.island, s.body),
            None => of(island, self.islands.get(island)?.still.iter().find(|s| s.0 == body)?.1),
        }
    }
}

impl Works {
    /// What external row `i` did over the last step.
    pub(super) fn external(&self, i: usize) -> Given {
        match self {
            Self::Whole(solver) => solver.external(i),
            Self::Axles(axles) => axles.external(i),
        }
    }

    /// How many of its steps ran out of passes.
    pub(super) fn unsettled(&self) -> u64 {
        match self {
            Self::Whole(solver) => solver.stats().unsettled,
            Self::Axles(axles) => axles.unsettled(),
        }
    }

    /// Joint `k`'s free coordinate and its rate.
    fn joint_motion(&self, k: usize) -> (f64, f64) {
        match self {
            Self::Whole(solver) => solver.joint_motion(k),
            Self::Axles(axles) => axles.motion(k),
        }
    }
}

impl Island {
    /// The model coupling `k`'s effort, N or N·m.
    fn coupling_effort(&self, k: usize) -> f64 {
        match &self.works {
            Works::Whole(solver) => solver.coupling_effort(k),
            Works::Axles(_) => 0.0,
        }
    }
}

impl World {
    /// A step of `h` of the machine `island` by its whole solver.
    pub(super) fn step_whole(&self, island: &mut Island, seats: &Seats, h: f64) {
        let Island { works: Works::Whole(solver), bodies, joints, own, touches, rows, .. } = island else { return };
        solver.set_step(h);
        self.lend(solver, bodies, joints);
        self.lend_rows(solver, (own, touches), seats, rows);
        solver.step();
    }

    /// Puts every one of `bodies` where its tree has it, with the forces, drives and friction of the coming step.
    fn lend(&self, solver: &mut Solver, bodies: &mut [Part], joints: &[(usize, usize)]) {
        for part in bodies {
            let Some(l) = self.trees.get(part.tree).and_then(|t| t.links.get(part.link)) else { continue };
            if part.mass != l.mass || part.inertia != l.inertia {
                (part.mass, part.inertia) = (l.mass, l.inertia);
                solver.set_mass(part.body, l.mass, l.inertia);
            }
            if part.slowed || l.damping != Si::ZERO {
                part.slowed = l.damping != Si::ZERO;
                solver.set_drag(part.body, six_by_six(&l.damping.rotated(DMat3::from_quat(l.pose.rotation))));
            }
            // The solver's speeds are those its bodies went by over the step, half way between its two ends (`½ h ω² r` off the tree's
            // for a part that swings, and that is half of what holds it to its circle). So it goes on from its own unless the world has
            // moved the part, or changed how it moves, since.
            if part.told != Some((l.pose, l.v)) {
                let (velocity, spin) = (l.v.lin, l.v.ang);
                let state = BodyState { at: l.pose.position, turn: l.pose.rotation, velocity, spin };
                solver.put_body(part.body, &state);
            }
            if l.force != DVec3::ZERO {
                solver.apply_force(part.body, l.force, l.pose.position);
            }
            if l.torque != DVec3::ZERO {
                solver.apply_moment(part.body, l.torque);
            }
            for r in l.riders.iter().filter(|r| r.force != DVec3::ZERO || r.torque != DVec3::ZERO) {
                solver.apply_force(part.body, r.force, l.pose.transform_point(r.offset.position));
                solver.apply_moment(part.body, r.torque);
            }
        }
        for &(j, k) in joints {
            let Some(j) = self.joints.get(j) else { continue };
            solver.set_drive(k, j.drive, j.drive_damping);
            let friction = match j.desc.kind {
                kn_articulation::JointKind::Slider { .. } => j.desc.friction.force.value(),
                _ => j.desc.friction.torque.value(),
            };
            if solver.joint_friction(k).is_some_and(|f| f != friction) {
                solver.set_joint_friction(k, friction);
            }
            if let JointPlace::Tree { tree, link } = j.place
                && let Some(q) = self.trees.get(tree).and_then(|t| t.links.get(link)).and_then(coordinate)
            {
                solver.put_joint(k, q);
            }
        }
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
        let whole = built.islands.par_iter_mut().filter(|i| !i.out && matches!(i.works, Works::Whole(_)));
        whole.for_each(|island| {
            for part in &mut island.bodies {
                part.told = self.trees.get(part.tree).and_then(|t| t.links.get(part.link)).map(|l| (l.pose, l.v));
            }
        });
        true
    }

    /// Stops every tree with a part its solver gives no finite place or speed; which.
    fn stop_lost(&mut self, built: &Built) -> Vec<usize> {
        let whole =
            |s: &BodyState| s.at.is_finite() && s.turn.is_finite() && s.velocity.is_finite() && s.spin.is_finite();
        let gone = |i: &Island| {
            let stands = |p: &&Part| match &i.works {
                Works::Whole(solver) => whole(&solver.body_state(p.body)),
                Works::Axles(axles) => axles.stands(p.tree),
            };
            i.bodies.iter().filter(|p| !stands(p)).map(|p| p.tree).collect::<Vec<_>>()
        };
        let stand = |i: &&Island| match &i.works {
            Works::Whole(solver) => solver.whole(),
            Works::Axles(axles) => axles.all_stand(),
        };
        let mut lost: Vec<usize> =
            built.islands.par_iter().with_min_len(MACHINES).filter(|i| !stand(i)).flat_map_iter(gone).collect();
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
            let Some(works) = built.islands.get(island).filter(|i| !i.out).map(|i| &i.works) else { return };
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
                let (q, qd) = works.joint_motion(k);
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
        self.joints.par_iter_mut().with_min_len(LISTED).enumerate().for_each(|(ji, j)| {
            let Some((island, k)) = built.seats.joint(ji) else { return };
            let solver = match built.islands.get(island).filter(|i| !i.out).map(|i| &i.works) {
                Some(Works::Whole(solver)) => solver,
                Some(Works::Axles(axles)) => {
                    j.load = axles.load(k);
                    return;
                }
                None => return,
            };
            let Some(r) = solver.joint_reaction(k) else { return };
            let Some(child) = built.state(island, j.child) else { return };
            let seat = built.seats.seat(j.child).map_or(kn_math::DQuat::IDENTITY, |s| s.on.rotation);
            let inv = (child.turn * seat * j.desc.frame_child).inverse();
            j.load = JointLoad { force: inv * r.force, moment: inv * r.moment };
            if j.place == JointPlace::Loop {
                // What the other solver would start a loop's rows from.
                let [x, y, z] = (r.force * h).to_array();
                (j.lambda, j.lambda_step, j.let_go) = ([x, y, z, 0.0, 0.0, 0.0], h, 0.0);
                j.before = [r.force.x, r.force.y, r.force.z, 0.0, 0.0, 0.0];
            }
        });
        self.take_efforts(built, h, |i| !i.out);
        let rows = self.externals.par_iter_mut().with_min_len(LISTED).zip(&built.seats.row);
        rows.for_each(|(e, on)| {
            if let Some((island, i)) =
                on.and_then(|(island, i)| Some((built.islands.get(island).filter(|i| !i.out)?, i)))
            {
                rows::keep(e, island.works.external(i), h);
            }
        });
        self.keep_touches(built);
        if self.has_riders {
            self.read_welds(h);
        }
    }

    /// The couplings' efforts, and their impulses over a step of `h`, for those `of` the machines.
    pub(super) fn take_efforts(&mut self, built: &Built, h: f64, of: impl Fn(&Island) -> bool) {
        for island in built.islands.iter().filter(|i| of(i)) {
            for (k, &ci) in island.couplings.iter().enumerate() {
                if let Some(c) = self.couplings.get_mut(ci) {
                    c.load = island.coupling_effort(k);
                    c.lambda = c.load * h;
                }
            }
        }
    }

    /// The end of a step the machine solver took: the forces put on it spent, and its pins' friction by their load.
    pub(crate) fn machine_finish(&mut self) {
        let paced = &self.paced;
        // What was put on one that sat the step out is still to act.
        let made = self.trees.par_iter_mut().with_min_len(LISTED).enumerate().filter(|(t, _)| !paced.sits_out(*t));
        made.flat_map_iter(|(_, t)| &mut t.links).for_each(|l| {
            (l.force, l.torque) = (DVec3::ZERO, DVec3::ZERO);
            for r in &mut l.riders {
                (r.force, r.torque) = (DVec3::ZERO, DVec3::ZERO);
            }
        });
        self.update_anchors();
        self.rub_bearings();
    }
}

/// The rows of a spatial matrix about a body's centre with the speeds first, then the turning.
fn six_by_six(c: &Si) -> [[f64; 6]; 6] {
    let turned = c.al.transpose();
    let row = |a: &DMat3, b: &DMat3, k: usize| {
        let [a, b] = [a.row(k), b.row(k)];
        [a.x, a.y, a.z, b.x, b.y, b.z]
    };
    let along = |k: usize| row(&c.ll, &turned, k);
    let about = |k: usize| row(&c.al, &c.aa, k);
    [along(0), along(1), along(2), about(0), about(1), about(2)]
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
