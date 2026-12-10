//! Loop joints' and contacts' forces held through the free motion.
//!
//! A loop joint's rows act only as impulses after each substep's free motion, along directions and through lever
//! arms fixed at the substep's start. A light link pulled hard through a loop, such as a sling's link under a heavy
//! load, then swings for a whole substep as if slack and is yanked back afterwards: the tension's transverse
//! stiffness `T / L` (its geometric stiffness) is left out of the step, and the link's swing grows once
//! `h √(T / (m L))` nears a third. Four slings of 1 kg links under a 576 kg block blew up at 240 Hz this way and
//! held at 720 Hz (Andrews, Teichmann and Kry, "Geometric stiffness for real-time constrained multibody dynamics",
//! *Computer Graphics Forum* 36(2), 2017, describe the instability).
//!
//! A contact on a tree's link is the same: a chain draped over a bar is held up by its contacts while its tension
//! pulls each link into the bar, and with the contacts' impulses only after the free motion each link was pulled
//! into the bar and rocked about its contact for a whole substep. A 60-link chain sliding off a bar gained 1.9 kJ
//! in three seconds, and more the more rows were solved (`kn-physics` test `a_chain_sliding_off_a_bar_keeps_its_energy`).
//!
//! So each loop joint's linear impulse and each contact's impulse (normal and friction) from the last substep is
//! held as a force through the next substep's free motion. A loop joint's acts at the anchor fixed in each link, so
//! its moment turns with the link through the Runge-Kutta stages as a tree joint's tension does; a contact's acts
//! where the bodies touched, its moment fixed at the substep's start. The rows then solve only the
//! change in the impulse, and the warm start leaves out what the free motion has already applied. Lone bodies are
//! the packed solver's and hold nothing. A joint stop's and a gear mesh's impulses are held the same way, as
//! generalized forces on the joints' coordinates.

use kn_articulation::{Held, JointPlace};
use kn_body::Place;
use kn_math::DVec3;

use crate::Scene;
use crate::rows::Row;

impl Scene<'_> {
    /// Gives each tree that holds forces ([`Scene::holds`]) the loop joints' last linear impulses and its contacts'
    /// last impulses on its links, as forces held through this substep's free motion of `h`.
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
            let [x, y, z, ..] = j.lambda;
            let force = DVec3::new(x, y, z) / j.lambda_step;
            held.push((j.child, j.desc.anchor_child, force, true));
            held.push((j.parent, j.desc.anchor_parent, -force, true));
        }
        if h > 0.0 {
            for pair in self.lone.general.iter().filter_map(|&i| self.contacts.pairs().get(i)) {
                for p in self.contacts.points_of(pair) {
                    let t1 = p.normal.any_orthonormal_vector();
                    let [f1, f2] = p.lambda_t;
                    let force = (p.normal * p.lambda_n + t1 * f1 + p.normal.cross(t1) * f2) / h;
                    held.push((pair.b, p.local_b, force, false));
                    held.push((pair.a, p.local_a, -force, false));
                }
            }
        }
        self.hold_joint_forces(h);
        for (body, local, force, turns) in held {
            if force == DVec3::ZERO || !force.is_finite() {
                continue;
            }
            let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { continue };
            if !self.holds(tree) {
                continue;
            }
            let Some(t) = self.trees.get_mut(tree) else { continue };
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

    /// Whether tree `tree` holds forces through its free motion: an awake tree the general solver integrates.
    pub(crate) fn holds(&self, tree: usize) -> bool {
        self.lone.general_trees.binary_search(&tree).is_ok()
            && self.trees.get(tree).is_some_and(|t| !t.asleep && !t.links.is_empty())
    }

    /// A loop joint's linear row's kept impulse for this substep of `h`: what its held force applies over it.
    pub(crate) fn held_impulse(lambda: f64, lambda_step: f64, h: f64) -> f64 {
        if lambda_step > 0.0 { lambda * h / lambda_step } else { 0.0 }
    }

    /// Whether the free motion already applied this row's kept impulse on tree `tree`.
    pub(crate) fn applied_in_free_motion(&self, row: &Row, tree: usize) -> bool {
        row.held != 0.0 && self.holds(tree)
    }
}
