//! A tree given a new shape from inside: one of its joints' frames changed (a weld bent for good: plan 1.25).
//!
//! Forces inside a body move neither its centre of mass nor its momentum, so what bends a machine that hangs from nothing
//! shifts and turns it all: about its centre of mass the links' small moves carry no net momentum,
//! `Σ mᵢ Δxᵢ = 0` and `Σ (xᵢ × mᵢ Δxᵢ + Iᵢ Δθᵢ) = 0` (the internal motion of a free body: Goldstein, *Classical
//! Mechanics*, 3rd ed., section 1.2, taken over the move), and its momentum about its centre stays what it was. A tree
//! that hangs from the world is held there, and moves as the bend says.

use kn_body::{Pose, Sv};
use kn_math::{DMat3, DQuat, DVec3};

use super::{Link, Tree};

/// How a tree's links stood and moved before a change of its shape ([`Tree::keep_centre`]).
#[derive(Clone, Debug, Default)]
pub struct Stance(Vec<(Pose, Sv)>);

impl Stance {
    /// `tree`'s now.
    #[must_use]
    pub fn of(tree: &Tree) -> Self {
        Self(tree.links.iter().map(|l| (l.pose, l.v)).collect())
    }
}

/// A free tree's mass, centre, inertia about it, and momenta (linear, and angular about the centre), of its links' poses
/// and velocities as `at` gives them.
fn totals<'a>(links: impl Iterator<Item = (&'a Link, (Pose, Sv))> + Clone) -> (f64, DVec3, DMat3, Sv) {
    let mass: f64 = links.clone().map(|(l, _)| l.mass).sum();
    let centre = links.clone().map(|(l, (p, _))| p.position * l.mass).sum::<DVec3>() / mass;
    let (mut inertia, mut momentum) = (DMat3::ZERO, Sv::ZERO);
    for (l, (pose, v)) in links {
        let (own, arm) = (l.central_inertia(pose.rotation).aa, pose.position - centre);
        let outer = DMat3::from_cols(arm * arm.x, arm * arm.y, arm * arm.z);
        inertia += own + (DMat3::from_diagonal(DVec3::splat(arm.length_squared())) - outer) * l.mass;
        momentum += Sv::new(own * v.ang + arm.cross(v.lin * l.mass), v.lin * l.mass);
    }
    (mass, centre, inertia, momentum)
}

impl Tree {
    /// After a joint's frames changed and the links were moved to them ([`Tree::forward_kinematics`]): a free tree's
    /// centre of mass, its orientation as a whole and its momenta put back to what they were at `was`, by a rigid move and
    /// a rigid change of velocity. Nothing for a tree that hangs from the world, or whose links are no longer `was`'s.
    pub fn keep_centre(&mut self, was: &Stance, statics: &[Pose]) {
        if !self.is_free() || self.links.len() != was.0.len() {
            return;
        }
        let (mass, centre, _, momentum) = totals(self.links.iter().zip(was.0.iter().copied()));
        if mass <= 0.0 {
            return;
        }
        // The turn of the whole is found from the turns left over, to rounding: each pass leaves their square.
        for _ in 0..4 {
            let (_, at, inertia, _) = totals(self.links.iter().map(|l| (l, (l.pose, l.v))));
            let turned: DVec3 = self
                .links
                .iter()
                .zip(&was.0)
                .map(|(l, (old, _))| {
                    let own = l.central_inertia(l.pose.rotation).aa;
                    let moved = (l.pose.position - at) - (old.position - centre);
                    let half = 0.5 * ((l.pose.position - at) + (old.position - centre));
                    own * (l.pose.rotation * old.rotation.inverse()).to_scaled_axis() + half.cross(moved * l.mass)
                })
                .sum();
            let back = DQuat::from_scaled_axis(-(inertia.inverse() * turned));
            if let Some(root) = self.links.first_mut() {
                root.pose.position = centre + back * (root.pose.position - at);
                root.pose.rotation = (back * root.pose.rotation).normalize();
            }
            self.forward_kinematics(statics);
        }
        self.sync_velocities(statics);
        let (_, at, inertia, now) = totals(self.links.iter().map(|l| (l, (l.pose, l.v))));
        let (dw, dv) = (inertia.inverse() * (momentum.ang - now.ang), (momentum.lin - now.lin) / mass);
        if let Some(root) = self.links.first().map(|l| l.pose.position) {
            self.root_w += dw;
            self.root_v += dv + dw.cross(root - at);
        }
        self.sync_velocities(statics);
    }
}
