//! Loop joints', joint stops' and gear meshes' forces held through the free motion.
//!
//! A loop joint's rows act only as impulses after each substep's free motion, along directions and through lever
//! arms fixed at the substep's start. A light link pulled hard through a loop, such as a sling's link under a heavy
//! load, then swings for a whole substep as if slack and is yanked back afterwards: the tension's transverse
//! stiffness `T / L` (its geometric stiffness) is left out of the step, and the link's swing grows once
//! `h √(T / (m L))` nears a third. Four slings of 1 kg links under a 576 kg block blew up at 240 Hz this way and
//! held at 720 Hz (Andrews, Teichmann and Kry, "Geometric stiffness for real-time constrained multibody dynamics",
//! *Computer Graphics Forum* 36(2), 2017, describe the instability).
//!
//! So each loop joint's linear impulse from the last substep is held as a force through the next substep's free
//! motion, acting at the anchor fixed in each link, so its moment turns with the link through the Runge-Kutta stages
//! as a tree joint's tension does. The rows then solve only the change in the impulse, and the warm start leaves out
//! what the free motion has already applied. Lone bodies are the packed solver's and hold nothing. A joint stop's and
//! a gear mesh's impulses are held the same way, as generalized forces on the joints' coordinates.
//!
//! **A loop joint holds only what persisted** (#98). A held force predicts that the joint carries next substep what it
//! carried in the last: true of a steady load (a sling's tension), not of an impact, whose impulse is the moving
//! parts' momentum, spent in one substep. A steering cylinder slammed into its stop at 1 m/s took 6 kN·s on its rod's
//! ball, nearly along the cylinder; held, and then the next substep's answer to it held in turn, 0.32 kN·s across a
//! cylinder that carries no steady load across itself (its base eye is a cardan), the 3.5 kg the ball sees across the
//! cylinder was thrown at 100 m/s within one free motion, the ball opened 0.2 m, and the projection put the linkage on
//! its other assembly (the stress fleet and scene F). So a loop joint's held force is the part of its last substep's
//! linear force `f` that the substep before also carried, `f · clamp(f · f₀ / |f|², 0, 1)` with `f₀` the force before
//! (as a vector, so independent of the world's axes): a steady load is held whole from its second substep on, an
//! impact's impulse and a load that turns or reverses are not. Its rows are warm-started with the same part (the block
//! solve is exact: the warm start changes no answer, only what the free motion has already applied). A zero-order
//! hold's error is the signal's change over a sample (Franklin, Powell and Workman, *Digital Control of Dynamic
//! Systems*, 3rd ed., section 4.3.4); holding only what two samples agree on bounds what a held force can be wrong by
//! to the change between them.
//!
//! A stop kept in an island with a loop joint's rows is held the same way: an impact's impulses on a stop and on a
//! loop balance each other on the links between them (the steering cylinder's 4.1 kN·s on its stop against its ball's
//! 4.2 kN·s), and holding one whole while the other is held only as far as it persisted threw the cylinder's rod, 20 kg
//! as the stop then saw it, at 254 m/s. So are a coupling and an external row kept in one (decisions §866): a four-bar whose
//! crank and rocker are geared, let go from rest, took 0.5 MN on its gear in the first substep, and in the second had it
//! held on its crank with nothing yet held on the pin it had been balanced by. A stop and a coupling in an island without
//! loops are still held whole: an
//! impact's excess there drives only its own coordinate back off the stop, at about the speed it struck, and its row
//! takes it back. Held only as far as it persisted, a hinge striking its stop at four substeps lost three times the
//! angular momentum (8.2e-5 of it against 2.7e-5, `kn-physics` test
//! `a_hinge_striking_its_stop_keeps_its_angular_momentum`, before a free tree's momentum was kept exactly, decisions
//! §159): its first substep on the stop went without the steady push, and the projection took back the difference.
//!
//! **A stop holds what its joint leans on it with** (#43, `kn_articulation`'s `lean.rs`, decisions §560). "Its own
//! coordinate, at about the speed it struck" fails where the joint sees a light part between heavy ones: an impact's
//! 400 N·s held on the stops of sub-gram sliders under a 171 kg load threw them at 248 m/s. So the last impulse says only
//! that the joint leans on its stop, and the free motion finds how hard at each of its stages, as a constraint; the row
//! takes back the mean of that. What an external row (a muscle, a spring) loads a stop with is no part of the free motion, and
//! the stop holds nothing against it there: held alone, the stop's push threw its joint off and the rows fetched it back at
//! another place, so that a free pair of blocks pressed together gained momentum from itself (#156, decisions §768).
//! A stop kept with a loop joint's rows is held as they are, at what persisted, and either is cut where that would part a
//! loop (`held/cut.rs`).
//!
//! **So is what a loop carries on from a body's own rows**, a tyre's on its wheel, where nothing else bears on its tree
//! (`held/shoves.rs`).
//!
//! **Contacts are not held.** They once were (a chain draped over a bar, pulled into it by its tension, rocked about
//! its contacts for a whole substep and gained 1.9 kJ in 3 s), with the last substep's impulse and then the lesser of
//! the last two. Measured since (decisions §26): the draped chain holds its energy without, its fault since fixed
//! elsewhere; and held, a chain over a bar carrying a load stepped on and then held gained 8.4 kJ in 2 s at 60 Hz and
//! four substeps with the lesser of the last two, and 718 kJ with the last, where it loses energy unheld. The one test
//! a contact's hold still carried, a welded box sticking on a 20° slope, is held by its friction cancelling the free
//! motion's drift in its biased pass instead, as the packed solver's does (`solve.rs`, `drift.rs`).

use kn_articulation::{Held, HeldRow, JointEntry, JointPlace, Tree};
use kn_body::Place;
use kn_math::DVec3;

use crate::Scene;
use crate::home::through;
use crate::rows::Side;
use crate::view::View;

/// Links and joints a task goes through, at least.
const LINKS: usize = 128;
const ENTRIES: usize = 512;

mod cut;
mod flung;
mod shoves;

pub(crate) use flung::start;
pub(crate) use shoves::shoves;

/// What the stops on tree `t` held through its free motion, as it found it (`kn_articulation`'s `lean.rs`): each one's joint and
/// its push.
pub(crate) fn leaned(t: &kn_articulation::Tree) -> impl Iterator<Item = (usize, f64)> {
    t.held.iter().filter(|k| k.stop).filter_map(|k| Some((k.joint?, k.tau.x)))
}

impl Scene<'_> {
    /// Gives each tree that holds forces ([`Scene::holds`]) the loop joints' last linear impulses on its links, as
    /// forces held through this substep's free motion of `h`.
    pub(crate) fn hold_forces(&mut self, h: f64) {
        let grain = self.trees_a_task(LINKS);
        let _ = through(self.trees, (grain, &self.lone.general_trees), |_, t| t.held.clear());
        // (body, point in its frame, force, joint)
        let mut held = Vec::new();
        for &joint in &self.lone.roster.loops {
            let Some(j) = self.joints.get_mut(joint) else { continue };
            if j.place != JointPlace::Loop || j.lambda_step <= 0.0 {
                continue;
            }
            j.let_go = 0.0;
            let force = Self::held_loop(j);
            held.push((j.child, j.desc.anchor_child, force, joint));
            held.push((j.parent, j.desc.anchor_parent, -force, joint));
        }
        let holding = self.carry_externals();
        self.hold_joint_forces(&holding, h);
        for (body, local, force, joint) in held {
            if force == DVec3::ZERO || !force.is_finite() {
                continue;
            }
            let Some(b) = self.bodies.get(body) else { continue };
            let Place::Link { tree, link } = b.place else { continue };
            // A rider's point in its link's frame.
            let local = b.rider.map_or(local, |r| r.offset.transform_point(local));
            if !self.holds(tree) {
                continue;
            }
            let Some(t) = self.trees.get_mut(tree) else { continue };
            let (moment, tau) = (DVec3::ZERO, DVec3::ZERO);
            t.held.push(Held { link, local, force, moment, tau, joint: Some(joint), stop: false, row: None });
        }
        // A composite link's riders' applied forces, each at its own centre of mass with its moment (`Rider::torque`
        // in `kn-articulation`).
        let (general, ridden) = (&self.lone.is_general, !self.lone.roster.unridden);
        let _ = through(self.trees, (grain, &self.lone.general_trees), |ti, t| {
            let Tree { links, held, .. } = t;
            let links = if ridden && !t.asleep && general.get(ti) == Some(&true) { links.as_slice() } else { &[][..] };
            for (link, l) in links.iter().enumerate() {
                for r in l.riders.iter().filter(|r| r.force != DVec3::ZERO || r.torque != DVec3::ZERO) {
                    held.push(Held {
                        link,
                        local: r.offset.position,
                        force: r.force,
                        moment: r.torque,
                        tau: DVec3::ZERO,
                        joint: None,
                        stop: false,
                        row: None,
                    });
                }
            }
            held.sort_by_key(|k| k.link);
        });
        self.cut_held(h);
    }

    /// Gives the trees that hold forces the joint stops' and the gear meshes' last impulses on their joints'
    /// coordinates, as generalized forces held through this substep's free motion of `h`: a cylinder's rod driven at 30
    /// kN against its stop was thrown off it by the drive in every free motion after the stop's impulse, and came back
    /// past it (`kn-physics` test `a_boom_lifted_by_its_cylinder_stays_within_its_stops_and_on_its_pin`).
    fn hold_joint_forces(&mut self, holding: &[usize], h: f64) {
        if h <= 0.0 {
            return;
        }
        let stop = |joint: usize, j: &mut JointEntry| {
            let JointPlace::Tree { tree, link } = j.place else { return None };
            j.held = [Self::held_stop(j, 3, h), Self::held_stop(j, 4, h)];
            let [lower, upper] = j.held;
            if lower == 0.0 && upper == 0.0 {
                return None;
            }
            // The lower stop pushes along the coordinate, the upper against it (`rows.rs`).
            let push = (lower - upper) / h;
            // Both at once (a joint with no travel) hold it from either side: neither is let go of. Nor is one solved
            // with a loop, already held only as far as it persisted, as the loop is.
            let stop = (lower == 0.0 || upper == 0.0) && !j.persist;
            Some((tree, link, DVec3::new(push, 0.0, 0.0), Some(joint), stop, None))
        };
        let mut held: Vec<_> = through(self.joints, (ENTRIES, &[]), stop).into_iter().flatten().collect();
        let mut shoves = Vec::new();
        for (ci, c) in self.couplings.iter().enumerate() {
            let place = |joint: usize| self.joints.get(joint).and_then(crate::rows::moving);
            match c.compliant.as_deref() {
                // A compliant coupling's rows each push their joints by their coefficients (`rows.rs`): its nodes'
                // pressures on its ports, held as a ratio coupling's impulse is, so the free motion carries the oil's
                // push on a load (a boom on its cylinder) as the rows will, and the load's other joints do not fall
                // from under it.
                Some(compliant) => {
                    for (row, &lambda) in compliant.rows.iter().zip(&compliant.lambda) {
                        for &(k, coefficient) in row {
                            if let Some((tree, link)) = c.terms.get(k).and_then(|t| place(t.0)) {
                                held.push((
                                    tree,
                                    link,
                                    DVec3::new(coefficient * lambda / h, 0.0, 0.0),
                                    None,
                                    false,
                                    None,
                                ));
                            }
                        }
                    }
                }
                None => {
                    for &(joint, ratio) in &c.terms {
                        if let Some((tree, link)) = place(joint) {
                            let tau = DVec3::new(ratio * c.lambda * (1.0 - c.let_go) / h, 0.0, 0.0);
                            held.push((tree, link, tau, None, false, Some(HeldRow::Coupling(ci))));
                        }
                    }
                }
            }
        }
        // An external row on joints' coordinates holds its impulse as a stop does (`external.rs`, `held_external`).
        for &ei in holding {
            let sides = self.external_sides(ei);
            let lambda = self.held_external(ei, &sides, h);
            if lambda == 0.0 {
                continue;
            }
            let binds = self
                .externals
                .get(ei)
                .is_some_and(|e| e.stiff || !matches!(e.kind, kn_articulation::ExternalKind::Compliant { .. }));
            let row = if binds { HeldRow::External(ei) } else { HeldRow::Spring(ei) };
            for side in sides {
                match side {
                    Side::Dof { tree, link, j } => {
                        held.push((tree, link, j * (lambda / h), None, false, Some(row)));
                    }
                    Side::Body { tree, link, j, .. } => shoves.push((tree, link, j * (lambda / h), ei)),
                    Side::Still => {}
                }
            }
        }
        self.shove(shoves);
        for (tree, link, tau, joint, stop, row) in held {
            if tau == DVec3::ZERO || !tau.is_finite() || !self.holds(tree) {
                continue;
            }
            if let Some(t) = self.trees.get_mut(tree) {
                t.held.push(Held {
                    link,
                    local: DVec3::ZERO,
                    force: DVec3::ZERO,
                    moment: DVec3::ZERO,
                    tau,
                    joint,
                    stop,
                    row,
                });
            }
        }
    }

    /// Holds what carried rows push the links of their trees with (`held/shoves.rs`): tree, link, push and row.
    fn shove(&mut self, shoves: Vec<(usize, usize, kn_body::Sv, usize)>) {
        for (tree, link, push, ei) in shoves {
            let holds = self.holds(tree);
            if let Some(t) = self.trees.get_mut(tree).filter(|_| holds)
                && let Some(l) = t.links.get(link)
            {
                let moment = push.ang + (l.dyn_.at - l.pose.position).cross(push.lin);
                t.held.push(Held {
                    link,
                    local: DVec3::ZERO,
                    force: push.lin,
                    moment,
                    tau: DVec3::ZERO,
                    joint: None,
                    stop: false,
                    row: Some(HeldRow::Spring(ei)),
                });
            }
        }
    }

    /// Takes down what each stop held through the free motion, `leaned` ([`leaned`]) of each tree: its row takes back no more
    /// (`rows.rs`).
    pub(crate) fn keep_leaned(&mut self, leaned: impl IntoIterator<Item = (usize, f64)>, h: f64) {
        for (joint, push) in leaned {
            if let Some(j) = self.joints.get_mut(joint) {
                j.held = if push >= 0.0 { [push * h, 0.0] } else { [0.0, -push * h] };
            }
        }
    }

    /// A loop joint's held linear force, world, N: the part of its last substep's force that the substep before also
    /// carried (see the module documentation), less what the free motion let go of (`held/cut.rs`).
    pub(crate) fn held_loop(j: &JointEntry) -> DVec3 {
        if j.lambda_step <= 0.0 {
            return DVec3::ZERO;
        }
        let [x, y, z, ..] = j.lambda;
        let force = DVec3::new(x, y, z) / j.lambda_step;
        let [bx, by, bz, ..] = j.before;
        force * (persisted(force.dot(DVec3::new(bx, by, bz)), force.length_squared()) * (1.0 - j.let_go))
    }

    /// Stop `at` (3 the lower, 4 the upper) of a tree joint: its held impulse over a substep of `h` (its kept impulse
    /// is at `h`, `World::rescale_impulses`), whole, or as far as it persisted where it was kept with a loop joint's
    /// rows (see the module documentation).
    pub(crate) fn held_stop(j: &JointEntry, at: usize, h: f64) -> f64 {
        let kept = j.lambda.get(at).copied().unwrap_or(0.0);
        if !j.persist || h <= 0.0 {
            return kept;
        }
        let (force, before) = (kept / h, j.before.get(at).copied().unwrap_or(0.0));
        kept * persisted(force * before, force * force)
    }
}

/// The share of the last force `f` that the force before, `f₀`, also carried: `clamp(f · f₀ / |f|², 0, 1)` from the
/// two products, none if the last force is none or either is not finite.
#[must_use]
pub fn persisted(dot: f64, squared: f64) -> f64 {
    if squared > 0.0 && dot.is_finite() && squared.is_finite() {
        kn_math::det::clamp(dot / squared, 0.0, 1.0)
    } else {
        0.0
    }
}
