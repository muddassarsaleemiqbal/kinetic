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
//! **Contacts are not held.** They once were (a chain draped over a bar, pulled into it by its tension, rocked about
//! its contacts for a whole substep and gained 1.9 kJ in 3 s), with the last substep's impulse and then the lesser of
//! the last two. Measured since (decisions §26): the draped chain holds its energy without, its fault since fixed
//! elsewhere; and held, a chain over a bar carrying a load stepped on and then held gained 8.4 kJ in 2 s at 60 Hz and
//! four substeps with the lesser of the last two, and 718 kJ with the last, where it loses energy unheld. The one test
//! a contact's hold still carried, a welded box sticking on a 20° slope, is held by its friction cancelling the free
//! motion's drift in its biased pass instead, as the packed solver's does (`solve.rs`, `drift.rs`).

use kn_articulation::{Held, JointPlace, Tree};
use kn_body::Place;
use kn_math::DVec3;

use crate::Scene;
use crate::view::View;

impl Scene<'_> {
    /// Gives each tree that holds forces ([`Scene::holds`]) the loop joints' last linear impulses on its links, as
    /// forces held through this substep's free motion of `h`.
    pub(crate) fn hold_forces(&mut self, h: f64) {
        for t in self.trees.iter_mut() {
            t.held.clear();
            t.held_from_outside = false;
        }
        // (body, point in its frame, force, whether the moment turns with the link, the body at the other end)
        let mut held = Vec::new();
        for j in self.joints.iter() {
            if j.place != JointPlace::Loop || j.lambda_step <= 0.0 {
                continue;
            }
            let [x, y, z, ..] = j.lambda;
            let force = DVec3::new(x, y, z) / j.lambda_step;
            held.push((j.child, j.desc.anchor_child, force, true, j.parent));
            held.push((j.parent, j.desc.anchor_parent, -force, true, j.child));
        }
        self.hold_joint_forces(h);
        for (body, local, force, turns, other) in held {
            if force == DVec3::ZERO || !force.is_finite() {
                continue;
            }
            let Some(b) = self.bodies.get(body) else { continue };
            let Place::Link { tree, link } = b.place else { continue };
            let own =
                self.bodies.get(other).is_some_and(|o| matches!(o.place, Place::Link { tree: t, .. } if t == tree));
            // A rider's point in its link's frame.
            let local = b.rider.map_or(local, |r| r.offset.transform_point(local));
            if !self.holds(tree) {
                continue;
            }
            let Some(t) = self.trees.get_mut(tree) else { continue };
            t.held_from_outside |= !own;
            let entry = if turns {
                Held { link, local, force, moment: DVec3::ZERO, tau: DVec3::ZERO }
            } else {
                // A contact acts where the bodies touch, not at a point of the link: a thin link spinning about its
                // own axis carried a point fixed in it off the contact, the force then turned it faster, and a
                // rope's links over a sheave spun up and kicked it off.
                let r = t.links.get(link).map_or(DVec3::ZERO, |l| l.pose.rotation * local);
                Held { link, local: DVec3::ZERO, force, moment: r.cross(force), tau: DVec3::ZERO }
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
        for j in self.joints.iter() {
            let JointPlace::Tree { tree, link } = j.place else { continue };
            // The lower stop pushes along the coordinate, the upper against it (`rows.rs`).
            let push = j.lambda.get(3).copied().unwrap_or(0.0) - j.lambda.get(4).copied().unwrap_or(0.0);
            held.push((tree, link, DVec3::new(push / h, 0.0, 0.0)));
        }
        for c in self.couplings.iter() {
            for &(joint, ratio) in &c.terms {
                if let Some(JointPlace::Tree { tree, link }) = self.joints.get(joint).map(|j| j.place) {
                    held.push((tree, link, DVec3::new(ratio * c.lambda / h, 0.0, 0.0)));
                }
            }
        }
        for (tree, link, tau) in held {
            if tau == DVec3::ZERO || !tau.is_finite() || !self.holds(tree) {
                continue;
            }
            if let Some(t) = self.trees.get_mut(tree) {
                t.held.push(Held { link, local: DVec3::ZERO, force: DVec3::ZERO, moment: DVec3::ZERO, tau });
            }
        }
    }

    /// A loop joint's linear row's kept impulse for this substep of `h`: what its held force applies over it.
    pub(crate) fn held_impulse(lambda: f64, lambda_step: f64, h: f64) -> f64 {
        if lambda_step > 0.0 { lambda * h / lambda_step } else { 0.0 }
    }
}
