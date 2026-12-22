//! What the drives on a tree's joints do to its points within a step, for the path check and the search's reach
//! (#83). A drive changes its joint's rate within a step as an applied force changes a link's velocity, and the
//! velocities the path check and the search read are the step's start's: a drive that turns a link back within a step
//! took it, unlooked for, through what its contacts were found against.
//!
//! The bound is the one an applied force has (`World::push_on`), from the joint's own link's mass or inertia: the
//! articulated inertia a drive works against (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, §7.3, `D = Sᵀ Iᴬ
//! S`) is at least the link's own, its outboard links and the implicit damper's armature only adding to it, so the
//! joint's rate changes by at most `|τ| h / m` (a slider) or `|τ| h / I` (a hinge, `I` its inertia about the axis).
//! The link and its outboard links are carried by that change. The drive's reaction on the rest of the tree is not
//! carried here: carried as if the tree were rigid, as a pushed link's motion is, it claimed 30 to 97 m/s a step on
//! every link of scene A's 164-link machine, its search's reach a fifth of a metre, and the machine's steering test ran
//! over 30 times as long and opened a loop past 1 mm. Its true size is the tree's response to the drive (`kicks.rs`,
//! #102), from its articulated inertias.

use super::World;
use kn_articulation::{JointKind, Link, Parent, Tree};
use kn_math::DVec3;

impl World {
    /// The most the drives on tree `tree`'s joints change the speed of a point within `reach` of `at`, on its link
    /// `link`, over the coming step.
    pub(super) fn drive_on(&self, tree: usize, link: usize, at: DVec3, reach: f64) -> f64 {
        let Some(t) = self.trees.get(tree) else { return 0.0 };
        let h = self.settings.step.value();
        t.links
            .iter()
            .enumerate()
            .filter_map(|(c, l)| {
                let (axis, drive, damping) = self.drive_of(l)?;
                let slider = axis.is_none();
                let own = axis.map_or(l.mass, |n| about(l, n));
                let rate = l.qd.length();
                // The joint's rate change: the drive's and its damper's force over the step, against the link's own
                // mass or inertia and the damper's armature `h c` (`kn-articulation`, the implicit drive).
                let resist = own + h * damping;
                let jump = if resist > 0.0 { (drive + damping * rate) * h / resist } else { 0.0 };
                let off = (at - l.pose.position).length() + l.joint.as_ref().map_or(0.0, |j| j.1.anchor_child.length());
                let carried = match outboard(t, link, c) {
                    true if slider => jump,
                    true => jump * (off + reach),
                    false => 0.0,
                };
                Some(carried)
            })
            .sum()
    }

    /// Whether any of tree `t`'s joints is driven.
    pub(super) fn driven(&self, t: &Tree) -> bool {
        t.links.iter().any(|l| self.drive_of(l).is_some())
    }

    /// A link's joint's drive, if it is a driven hinge or slider: a hinge's axis (world), none for a slider, and the
    /// drive's force (or torque) and damping, their sizes.
    fn drive_of(&self, l: &Link) -> Option<(Option<DVec3>, f64, f64)> {
        let (j, desc) = l.joint.as_ref()?;
        let e = self.joints.get(*j)?;
        if e.drive == 0.0 && e.drive_damping == 0.0 {
            return None;
        }
        let axis = match desc.kind {
            JointKind::Slider { .. } => None,
            JointKind::Hinge { .. } => Some(l.pose.rotation * (desc.frame_child * DVec3::X)),
            JointKind::Fixed
            | JointKind::Pin { .. }
            | JointKind::Socket { .. }
            | JointKind::Ball
            | JointKind::Bushing(_) => return None,
        };
        Some((axis, e.drive.abs(), e.drive_damping.abs()))
    }
}

/// Whether link `link` of tree `t` is link `c` or hangs from it.
fn outboard(t: &Tree, link: usize, c: usize) -> bool {
    let mut i = link;
    loop {
        if i == c {
            return true;
        }
        match t.links.get(i).map(|l| l.parent) {
            Some(Parent::Link(p)) if p >= c => i = p,
            _ => return false,
        }
    }
}

/// A link's moment of inertia about an axis `n` (world, unit) through its centre.
fn about(l: &Link, n: DVec3) -> f64 {
    let local = l.pose.rotation.conjugate() * n;
    let sq = local * local;
    l.inertia.dot(sq)
}
