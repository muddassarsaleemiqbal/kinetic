//! Which joint of a loop the solver holds by rows. A loop is a tree and one joint more, and that one has no coordinate:
//! no stops, no spring, no drive, no gear on it, and a slider cannot be one at all. The last joint added closes a loop,
//! so what a linkage could do depended on the order it was built in: a cylinder's rod slid into its barrel after both
//! were pinned was refused, and a boom's stops, put on with its last pin, were never felt.
//!
//! So a joint that needs its coordinate goes into the tree, and a plain pin or ball of its loop is cut in its place
//! (`loosened.rs`, `cut_to_loop`): one with no stops, spring, drive, gear or member of its own, whose dry friction the
//! rows carry too (`kn-constraint`, `turning.rs`). The joint goes in when it is added, or later, when it is first driven,
//! geared or pushed by a row of its own. Which joint is cut changes no motion, as which one was last never did.

use kn_articulation::{Compliance, ExternalSide, JointDesc, JointKind, JointPlace, Parent};
use kn_body::Place;

use super::World;

impl World {
    /// Whether a joint works through its coordinate: a slider or a bushing, or one with stops or a spring.
    pub(super) fn needs_coordinate(desc: &JointDesc) -> bool {
        matches!(desc.kind, JointKind::Slider { .. } | JointKind::Bushing(_) | JointKind::Hinge { limits: Some(_) })
            || (desc.compliance != Compliance::default() && desc.kind.clearance().is_none())
    }

    /// Whether anything acts on joint `ji`'s coordinate: a drive, a spring, a coupling or an external row.
    pub(super) fn is_driven(&self, ji: usize) -> bool {
        self.joints
            .get(ji)
            .is_some_and(|j| j.drive != 0.0 || j.drive_damping != 0.0 || j.desc.compliance != Compliance::default())
            || self.couplings.iter().any(|c| c.terms.iter().any(|&(k, _)| k == ji))
            || self
                .externals
                .iter()
                .flat_map(|e| e.sides.iter().flatten())
                .any(|s| matches!(s, ExternalSide::Dof { joint, .. } if *joint == ji))
    }

    /// Whether a tree's joint can be held by rows with nothing of it lost.
    fn is_plain(&self, ji: usize) -> bool {
        self.joints.get(ji).is_some_and(|j| {
            matches!(j.desc.kind, JointKind::Hinge { limits: None } | JointKind::Ball) && j.desc.member.is_none()
        }) && !self.is_driven(ji)
            && !self.yielding.contains_key(&ji)
            && !self.locks.contains_key(&ji)
    }

    /// Makes `child` the free root of a tree `parent` is not in, by cutting a plain joint above it, and one between the
    /// two where `parent` hangs from it: its tree. `None`, cutting nothing, where a joint in the way is not plain.
    pub(super) fn make_root(&mut self, parent: usize, child: usize) -> Option<usize> {
        let Place::Link { tree, link } = self.bodies.get(child)?.place else { return None };
        let t = self.trees.get(tree)?;
        let above = match t.links.get(link)?.parent {
            Parent::Free => None,
            _ => Some(t.links.get(link)?.joint.map(|(j, _)| j).filter(|&j| self.is_plain(j))?),
        };
        // From the parent up to the child, if it is below it.
        let mut between = None;
        if let Some(Place::Link { tree: other, link: mut at }) = self.bodies.get(parent).map(|b| b.place)
            && other == tree
        {
            let mut below = false;
            while let Some(l) = t.links.get(at) {
                if at == link {
                    below = true;
                    break;
                }
                between = between.or(l.joint.map(|(j, _)| j).filter(|&j| self.is_plain(j)));
                let Parent::Link(up) = l.parent else { break };
                at = up;
            }
            if below && between.is_none() {
                return None;
            }
            between = between.filter(|_| below);
        }
        for ji in above.into_iter().chain(between) {
            self.let_part(ji, |world| world.cut_to_loop(ji));
        }
        self.tree_of(child)
    }

    /// Puts a joint that closes a loop into the tree, cutting another of its loop: `true` if it is in one now.
    pub(super) fn seat(&mut self, ji: usize) -> bool {
        let Some(j) = self.joints.get(ji) else { return false };
        let (parent, child, desc) = (j.parent, j.child, j.desc);
        match j.place {
            JointPlace::Tree { .. } => return true,
            JointPlace::Loop if desc.kind.clearance().is_none() => {}
            _ => return false,
        }
        self.explode_of(parent);
        self.explode_of(child);
        let place = self.make_root(parent, child).map(|tree| self.graft(parent, tree, ji, &desc));
        if let (Some(place), Some(j)) = (place, self.joints.get_mut(ji)) {
            j.place = place;
            (j.lambda, j.before, j.lambda_step) = ([0.0; 6], [0.0; 6], 0.0);
        }
        for body in [parent, child] {
            if let Some(t) = self.tree_of(body) {
                self.mark_unmerged(t);
            }
        }
        self.lone.resident = false;
        self.edits += 1;
        self.wake_joint(ji);
        place.is_some()
    }
}
