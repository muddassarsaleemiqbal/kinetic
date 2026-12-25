//! The armature that keeps a light link under a heavy pull within what the free motion's steps resolve.
//!
//! A link pulled at a lever `r` from its own joint by a force `F` swings about that joint as if on a spring of
//! stiffness `K ≈ |F| r`: the pull's geometric stiffness (Andrews, Teichmann and Kry, "Geometric stiffness for
//! real-time constrained multibody dynamics", *Computer Graphics Forum* 36(2), 2017). On the link's own inertia
//! `I` about its joint it swings at `ω = √(K / I)`. A 1 g link under 100 t, or a rope's 1 kg link under 5 t, swings
//! at `h ω` of 4 to 250 at 240 Hz, where the Runge-Kutta steps are stable only below 2.8 and resolve nothing above 1.
//!
//! Andrews et al. make such constraints stable by adding a diagonal, positive approximation of the geometric
//! stiffness to the mass matrix, scaled by `h²`: the implicit-Euler treatment of that stiffness. Here it is a joint
//! armature (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 9.6) of `max(0, h² K − I)`: a joint
//! that swings at `h ω ≤ 1` is untouched, and a stiffer one is slowed to `h ω ≈ 1`. That is selective mass scaling
//! (Olovsson, Simonsson and Unosson, "Selective mass scaling for explicit finite element analyses", *International
//! Journal for Numerical Methods in Engineering* 63, 2005): inertia added to the modes no step resolves. A light
//! link's own swing is what it changes; a load swinging on its rope has the load's inertia, beside which the
//! armature is 1e-4 or less.
//!
//! **Constant, so it cannot pump.** `K` is taken from the weight each joint carries, `F = m g` for the mass of the
//! subtree beyond each child's joint (in a free tree, see below), at that joint's fixed lever in the link, and `h` is
//! the world's set substep, not the substep or Runge-Kutta step of the moment. So a tree's armature never changes,
//! and its free motion is the exact flow of one system with a little more inertia, which conserves that system's
//! energy (the Runge-Kutta steps lose a little of it at `h ω ≈ 1`). Two earlier forms gained energy:
//! - an armature changed within a substep's stages made the stages integrate different systems (issue #42);
//! - one taken from each substep's transmitted force rose and fell twice a swing, a pendulum's tension peaking as its
//!   swing is fastest: each rise lent the armature `½ ΔA q̇²` of energy the bodies then took back, a parametric pump
//!   that gained 1 % of a 100 t pendulum's fall in 2.3 s.
//!
//! **What it takes it gives back, and no more** (#43, decisions §1108). The armature holds `½ A q̇²` that no body has: 1 MJ of it on the grams at the end of a
//! closed chain that had fallen with 26 kJ. It is no fault while it is only lent, but it was made from nothing in three places, and the bodies then drew
//! on it, 1 kJ a substep. The momenta's move (`momentum.rs`), after each substep and where trees are joined, set the joints' rates in the bodies' mass alone, and so gave the armature
//! whatever rate that left it: it now holds the armature's momentum too. A link hung from another joint kept the armature of the one before: it now has none. And an armature raised
//! on a joint that turned came up turning with it: it now comes up at rest, and the joint has to carry it along (`Tree::catch`), once the next free motion has ended, so that the rows
//! straight after it shut the loops that this wrenches: caught before it, a machine that slammed its steering into its stop opened a ball by 3.6 mm. One that a joint is given first, as its tree is
//! built, turns with it: the rates are its builder's.
//!
//! **A free tree hangs from nothing.** Hung from the world, a tree's joints carry what is beyond them. A free tree
//! rests on whatever touches it, and its root is only where its coordinates start: taking the root to carry the rest
//! gave seed 100756's 1 g capsule, as root, a ball to a 79 g cylinder with an armature 20 times its own inertia, for
//! the 7.6 kg block beyond, and the capsule turned 8.6 % fast in a quarter second's free fall; lying on the block, it
//! pressed on it at 1.8 N where 0.1 N held it, until its spin pumped to 3,700 rad/s (#43). Rooted at the cylinder,
//! nothing was added. So a free tree's joint pulls its parent with the lighter of the two sides' weights: the
//! child's subtree, or everything beyond the parent's own joint. A light link between two heavy ones keeps its
//! armature wherever the root is; one at a light end carries only that end.
//!
//! A pull above the weight (a pendulum's three times at the bottom of its swing, a snatch) gives `h ω` of √3 and
//! more, which the Runge-Kutta steps still hold to 2.8 and shorten their steps for.
//!
//! **Loop joints.** A loop joint's pull is not carried by the tree's joints but by its rows, which act after each
//! substep's free motion along directions and levers fixed at its start. A light link swung by it must turn through
//! at most [`MAX_TURN`] a substep, `h ω ≤ MAX_TURN`, or its swing grows: four slings of 1 kg links under a 4.6 t
//! block were spun to 500 rad/s at the set substeps, and the steps were split up to sixteenfold until they held. The
//! loop's force `F` at its anchor gives each joint between the anchor and the loop's other side a geometric
//! stiffness `K = |F| d`, `d` the joint's lever across its axis: to the anchor for the anchor's own link, and to the
//! next joint down for each link above it, as the tree's own joints take their levers (a diagonal of the geometric
//! stiffness, as Andrews et al. take one). `F` is the loop's share of the weight it carries (`kn-physics`, `World::loop_weight_shares`), from the
//! masses alone as the tree's own joints' is. A joint's [`LinkDynamics::loop_design`] is raised to twice the `K`
//! those shares give it whenever they give it more, and never lowered. Its armature makes `h ω = MAX_TURN` at that
//! design:
//! `A = h² K_design / MAX_TURN²`. A design from the rows' measured tension fed back on itself (see
//! `World::loop_weight_shares`).

use kn_body::{Pose, Sv};
use kn_math::DVec3;

use crate::joint::JointKind;
use crate::{Parent, Tree};

/// How much an armature may grow by the order its sums are taken in, and count as the same.
const SAME: f64 = 1.0 + 1e-9;
/// The most a joint may turn in one substep, in radians, and so the most a loop's tension may swing a link in one,
/// as `h ω`.
pub const MAX_TURN: f64 = 0.25;

impl Tree {
    /// Sets each link's armature for its joint's geometric stiffness (see the module), for gravity `g` and a free
    /// motion of the world's set substep `h`. Depends only on the tree's masses and joints, so it is the same for a
    /// tree from step to step. One raised on a joint comes up at rest, and catches its motion in the next free motion ([`Self::catch`]).
    pub fn set_stiffness_armature(&mut self, g: DVec3, h: f64) {
        let n = self.links.len();
        let weight = g.length();
        let subtree = self.subtree_masses();
        let total: f64 = self.links.iter().map(|l| l.mass).sum();
        let free = self.is_free();
        let mut stiffness = vec![0.0; n];
        for (link, &m) in self.links.iter().zip(&subtree) {
            let (Parent::Link(p), Some((_, desc))) = (link.parent, link.joint) else { continue };
            // A free tree may rest on either side of the parent: the pull is no more than the lighter side's weight,
            // the child's subtree or all that is beyond the parent's own joint (module documentation).
            let pull = if free { kn_math::det::min(m, total - subtree.get(p).copied().unwrap_or(0.0)) } else { m };
            // The child's joint in its parent's body frame, against the parent's own joint there.
            let own = self.links.get(p).and_then(|l| l.joint).map_or(DVec3::ZERO, |(_, d)| d.anchor_child);
            let lever = (desc.anchor_parent - own).length();
            if let Some(s) = stiffness.get_mut(p) {
                *s += pull * weight * lever;
            }
        }
        for (l, k) in self.links.iter_mut().zip(stiffness) {
            let loops = l.dyn_.loop_design / (MAX_TURN * MAX_TURN);
            let was = l.dyn_.geometric;
            l.dyn_.geometric = match l.joint {
                Some((_, desc)) if matches!(desc.kind, JointKind::Hinge { .. } | JointKind::Ball) => {
                    let wanted = h * h * (k + loops);
                    let own = own_inertia(l.mass, l.inertia, desc.anchor_child);
                    if wanted.is_finite() && wanted > own { wanted - own } else { 0.0 }
                }
                _ => 0.0,
            };
            // One given its first is as it was built, its rates its builder's.
            let whole = !l.dyn_.armed || l.dyn_.geometric <= was * SAME;
            l.dyn_.armed = true;
            l.dyn_.still = if whole {
                kn_math::det::min(l.dyn_.still, l.dyn_.geometric)
            } else {
                l.dyn_.still + l.dyn_.geometric - was
            };
        }
    }
}

impl Tree {
    /// Whether any joint has more armature than turns with it ([`Self::catch`]).
    #[must_use]
    pub fn lags(&self) -> bool {
        self.links.iter().any(|l| l.dyn_.still > 0.0)
    }

    /// The joints' rates once the armatures raised on them have come up to them, from the free motion's step `h` on in which they had `before`: an inelastic catch, the links' momenta and
    /// the armatures' kept (`Tree::move_to`; module documentation).
    pub fn catch(&mut self, before: &[DVec3], statics: &[Pose], g: DVec3, h: f64) {
        // Its first pass reads the links' velocities at the rates as they stand.
        if !self.articulated_body_with(statics, DVec3::ZERO, (0.0, h), Some(0.0)) {
            return;
        }
        let momenta: Vec<Sv> = self.links.iter().map(crate::Link::momentum).collect();
        let held: Vec<(f64, DVec3)> = self
            .links
            .iter()
            .zip(before)
            .map(|(l, &was)| {
                let spring = l.joint.map_or(0.0, |(_, desc)| crate::dynamics::spring_armature(&desc, h));
                let all = spring + l.dyn_.geometric;
                // What came up at rest has only what the free motion gave it.
                (all, if all > 0.0 { l.qd - was * (l.dyn_.still / all) } else { l.qd })
            })
            .collect();
        self.links.iter_mut().for_each(|l| l.dyn_.still = 0.0);
        self.move_to(&momenta, &held, 0.0);
        // The rows that come next are solved with the answer the free motion leaves, dampers and all.
        if self.articulated_body(statics, g, h) {
            self.refresh_velocities();
        }
    }

    /// Each link's mass with all its descendants'.
    fn subtree_masses(&self) -> Vec<f64> {
        let mut subtree: Vec<f64> = self.links.iter().map(|l| l.mass).collect();
        for j in (0..self.links.len()).rev() {
            let (Some(Parent::Link(p)), Some(&m)) = (self.links.get(j).map(|l| l.parent), subtree.get(j)) else {
                continue;
            };
            if let Some(s) = subtree.get_mut(p) {
                *s += m;
            }
        }
        subtree
    }
}

/// A link's mean moment of inertia about its joint's anchor `at` (body frame, centre of mass at the origin):
/// `(tr I_c + 2 m |at|²) / 3`.
#[must_use]
pub fn own_inertia(mass: f64, principal: DVec3, at: DVec3) -> f64 {
    (principal.x + principal.y + principal.z + 2.0 * mass * at.length_squared()) / 3.0
}

#[cfg(test)]
mod tests;
