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
//! as the stop then saw it, at 254 m/s. A stop in an island without loops, and a coupling, are still held whole: an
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
//! takes back the mean of that. In a tree an external row acts on, what that row loads a stop with is no part of the free
//! motion, so there a stop holds at least what persisted of its push (a person's knees locked under their muscles' rows).
//! A stop kept with a loop joint's rows is held as they are, at what persisted.
//!
//! **Contacts are not held.** They once were (a chain draped over a bar, pulled into it by its tension, rocked about
//! its contacts for a whole substep and gained 1.9 kJ in 3 s), with the last substep's impulse and then the lesser of
//! the last two. Measured since (decisions §26): the draped chain holds its energy without, its fault since fixed
//! elsewhere; and held, a chain over a bar carrying a load stepped on and then held gained 8.4 kJ in 2 s at 60 Hz and
//! four substeps with the lesser of the last two, and 718 kJ with the last, where it loses energy unheld. The one test
//! a contact's hold still carried, a welded box sticking on a 20° slope, is held by its friction cancelling the free
//! motion's drift in its biased pass instead, as the packed solver's does (`solve.rs`, `drift.rs`).

use kn_articulation::{ExternalSide, Held, HeldStop, JointEntry, JointPlace, Tree};
use kn_body::Place;
use kn_math::DVec3;

use crate::Scene;
use crate::rows::Side;
use crate::view::View;

impl Scene<'_> {
    /// Gives each tree that holds forces ([`Scene::holds`]) the loop joints' last linear impulses on its links, as
    /// forces held through this substep's free motion of `h`.
    pub(crate) fn hold_forces(&mut self, h: f64) {
        for t in self.trees.iter_mut() {
            t.held.clear();
        }
        // (body, point in its frame, force, whether the moment turns with the link)
        let mut held = Vec::new();
        for j in self.joints.iter() {
            if j.place != JointPlace::Loop || j.lambda_step <= 0.0 {
                continue;
            }
            let force = Self::held_loop(j);
            held.push((j.child, j.desc.anchor_child, force, true));
            held.push((j.parent, j.desc.anchor_parent, -force, true));
        }
        self.hold_joint_forces(h);
        for (body, local, force, turns) in held {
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
            let entry = if turns {
                Held { link, local, force, moment: DVec3::ZERO, tau: DVec3::ZERO, stop: None }
            } else {
                // A contact acts where the bodies touch, not at a point of the link: a thin link spinning about its
                // own axis carried a point fixed in it off the contact, the force then turned it faster, and a
                // rope's links over a sheave spun up and kicked it off.
                let r = t.links.get(link).map_or(DVec3::ZERO, |l| l.pose.rotation * local);
                Held { link, local: DVec3::ZERO, force, moment: r.cross(force), tau: DVec3::ZERO, stop: None }
            };
            t.held.push(entry);
        }
        // A composite link's riders' applied forces, each at its own centre of mass with its moment (`Rider::torque`
        // in `kn-articulation`).
        let general = &self.lone.general_trees;
        for (ti, t) in self.trees.iter_mut().enumerate() {
            if t.asleep || general.binary_search(&ti).is_err() {
                continue;
            }
            let Tree { links, held, .. } = t;
            for (link, l) in links.iter().enumerate() {
                for r in l.riders.iter().filter(|r| r.force != DVec3::ZERO || r.torque != DVec3::ZERO) {
                    held.push(Held {
                        link,
                        local: r.offset.position,
                        force: r.force,
                        moment: r.torque,
                        tau: DVec3::ZERO,
                        stop: None,
                    });
                }
            }
        }
        for t in self.trees.iter_mut() {
            t.held.sort_by_key(|k| k.link);
        }
    }

    /// Gives the trees that hold forces the joint stops' and the gear meshes' last impulses on their joints' coordinates,
    /// as generalized forces held through this substep's free motion of `h`: a cylinder's rod driven at 30 kN against
    /// its stop was thrown off it by the drive in every free motion after the stop's impulse, and came back past it
    /// (`kn-physics` test `a_boom_lifted_by_its_cylinder_stays_within_its_stops_and_on_its_pin`).
    fn hold_joint_forces(&mut self, h: f64) {
        if h <= 0.0 {
            return;
        }
        let mut held = Vec::new();
        // The trees an external row acts on: what it loads their stops with is no part of the free motion.
        let outside = self.outside_loads();
        for (joint, j) in self.joints.iter_mut().enumerate() {
            let JointPlace::Tree { tree, link } = j.place else { continue };
            j.held = [Self::held_stop(j, 3, h), Self::held_stop(j, 4, h)];
            let [lower, upper] = j.held;
            if lower == 0.0 && upper == 0.0 {
                continue;
            }
            // The lower stop pushes along the coordinate, the upper against it (`rows.rs`).
            let push = (lower - upper) / h;
            let floor = if outside.binary_search(&tree).is_ok() {
                let before = j.before.get(if push > 0.0 { 3 } else { 4 }).copied().unwrap_or(0.0);
                push.abs() * persisted(push.abs() * before, push * push)
            } else {
                0.0
            };
            // Both at once (a joint with no travel) hold it from either side: neither is let go of. Nor is one solved with
            // a loop, already held only as far as it persisted, as the loop is.
            let stop = ((lower == 0.0 || upper == 0.0) && !j.persist).then_some(HeldStop { joint, floor });
            held.push((tree, link, DVec3::new(push, 0.0, 0.0), stop));
        }
        for c in self.couplings.iter() {
            let place = |joint: usize| match self.joints.get(joint).map(|j| j.place) {
                Some(JointPlace::Tree { tree, link }) => Some((tree, link)),
                _ => None,
            };
            match c.compliant.as_deref() {
                // A compliant coupling's rows each push their joints by their coefficients (`rows.rs`): its nodes'
                // pressures on its ports, held as a ratio coupling's impulse is, so the free motion carries the oil's
                // push on a load (a boom on its cylinder) as the rows will, and the load's other joints do not fall
                // from under it.
                Some(compliant) => {
                    for (row, &lambda) in compliant.rows.iter().zip(&compliant.lambda) {
                        for &(k, coefficient) in row {
                            if let Some((tree, link)) = c.terms.get(k).and_then(|t| place(t.0)) {
                                held.push((tree, link, DVec3::new(coefficient * lambda / h, 0.0, 0.0), None));
                            }
                        }
                    }
                }
                None => {
                    for &(joint, ratio) in &c.terms {
                        if let Some((tree, link)) = place(joint) {
                            held.push((tree, link, DVec3::new(ratio * c.lambda / h, 0.0, 0.0), None));
                        }
                    }
                }
            }
        }
        // A rigid external row on joints' coordinates holds its impulse as a stop does (`external.rs`, `held_external`).
        for ei in 0..self.externals.len() {
            let sides = self.external_sides(ei);
            let lambda = self.held_external(ei, &sides, h);
            if lambda == 0.0 {
                continue;
            }
            for side in sides {
                if let Side::Dof { tree, link, j } = side {
                    held.push((tree, link, j * (lambda / h), None));
                }
            }
        }
        for (tree, link, tau, stop) in held {
            if tau == DVec3::ZERO || !tau.is_finite() || !self.holds(tree) {
                continue;
            }
            if let Some(t) = self.trees.get_mut(tree) {
                t.held.push(Held { link, local: DVec3::ZERO, force: DVec3::ZERO, moment: DVec3::ZERO, tau, stop });
            }
        }
    }

    /// The trees with an external row on them, sorted.
    fn outside_loads(&self) -> Vec<usize> {
        let mut trees: Vec<usize> = self
            .externals
            .iter()
            .flat_map(|e| e.sides.iter().flatten())
            .filter_map(|side| match *side {
                ExternalSide::Body { body, .. } => match self.bodies.get(body)?.place {
                    Place::Link { tree, .. } => Some(tree),
                    _ => None,
                },
                ExternalSide::Dof { joint, .. } => match self.joints.get(joint)?.place {
                    JointPlace::Tree { tree, .. } => Some(tree),
                    _ => None,
                },
            })
            .collect();
        trees.sort_unstable();
        trees.dedup();
        trees
    }

    /// Takes down what each stop held through the free motion, as its tree found it (`kn_articulation`'s `lean.rs`): its row
    /// takes back no more (`rows.rs`).
    pub(crate) fn keep_leaned(&mut self, h: f64) {
        for t in self.trees.iter() {
            for (stop, push) in t.held.iter().filter_map(|k| Some((k.stop?, k.tau.x))) {
                if let Some(j) = self.joints.get_mut(stop.joint) {
                    j.held = if push >= 0.0 { [push * h, 0.0] } else { [0.0, -push * h] };
                }
            }
        }
    }

    /// A loop joint's held linear force, world, N: the part of its last substep's force that the substep before also
    /// carried (see the module documentation).
    pub(crate) fn held_loop(j: &JointEntry) -> DVec3 {
        if j.lambda_step <= 0.0 {
            return DVec3::ZERO;
        }
        let [x, y, z, ..] = j.lambda;
        let force = DVec3::new(x, y, z) / j.lambda_step;
        let [bx, by, bz, ..] = j.before;
        force * persisted(force.dot(DVec3::new(bx, by, bz)), force.length_squared())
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
fn persisted(dot: f64, squared: f64) -> f64 {
    if squared > 0.0 && dot.is_finite() && squared.is_finite() {
        kn_math::det::clamp(dot / squared, 0.0, 1.0)
    } else {
        0.0
    }
}
