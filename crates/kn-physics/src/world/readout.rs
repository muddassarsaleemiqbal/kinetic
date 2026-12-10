//! The joint-load readout and breaking.
//!
//! A tree joint's load is the force its parent transmits into the child's subtree, `f = Iᴬ a + pᴬ` (Featherstone
//! 2008, section 7.3), from the last substep's articulated-body quantities with that substep's constraint impulses
//! (contacts, limits, couplings) included as forces. A loop joint's load is its rows' impulses over the substep.
//! Both are the solver's own forces: nothing is differentiated, so a teleport cannot show up as a load.

use kn_math::DVec3;

use super::rows::{Owner, Row, Side};
use super::{JointPlace, World};
use crate::articulation::{Parent, Tree};
use crate::joint::JointKind;
use crate::pose::Pose;
use crate::spatial::Sv;
use crate::structure::JointLoad;

impl World {
    /// Adds the last substep's row impulses to the links and joints they acted on.
    pub(crate) fn record_impulses(&mut self, rows: &[Row]) {
        for row in rows {
            for s in &row.sides {
                match *s {
                    Side::Body { tree, link, j } => {
                        if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                            l.dyn_.impulse += j * row.lambda;
                        }
                    }
                    Side::Dof { tree, link, j } => {
                        if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                            l.dyn_.joint_impulse += j * row.lambda;
                            if matches!(row.owner, Owner::Coupling(_)) {
                                l.dyn_.mesh_impulse += j * row.lambda;
                            }
                        }
                    }
                    Side::Still => {}
                }
            }
        }
    }

    /// Every joint's and coupling's load from the last substep.
    pub(crate) fn read_loads(&mut self, h: f64) {
        // Every awake tree that is not a lone body (which has no joint to load).
        for &ti in &self.lone.general_trees {
            if let Some(t) = self.trees.get_mut(ti)
                && !t.asleep
            {
                t.transmitted_forces(h);
            }
        }
        for ji in 0..self.joints.len() {
            let load = match self.joints.get(ji).map(|j| j.place) {
                Some(JointPlace::Tree { tree, link }) => {
                    let Some(t) = self.trees.get(tree) else { continue };
                    if t.asleep {
                        continue;
                    }
                    tree_joint_load(t, link, h)
                }
                Some(JointPlace::Loop) => self.loop_load(ji, h),
                _ => continue,
            };
            if let Some(j) = self.joints.get_mut(ji) {
                j.load = load;
            }
        }
        for c in &mut self.couplings {
            c.load = c.lambda / h;
        }
    }

    fn loop_load(&self, ji: usize, h: f64) -> JointLoad {
        let Some(j) = self.joints.get(ji) else { return JointLoad::default() };
        let (pa, pb) = (self.pose_of(j.parent), self.pose_of(j.child));
        let fa = pa.compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
        let fb = pb.compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
        let [l0, l1, l2, l3, l4, l5] = j.lambda;
        let force = (DVec3::X * l0 + DVec3::Y * l1 + DVec3::Z * l2) / h;
        let moment = match j.desc.kind {
            JointKind::Fixed => (DVec3::X * l3 + DVec3::Y * l4 + DVec3::Z * l5) / h,
            JointKind::Hinge { .. } => {
                let ax = fa.rotation * DVec3::X;
                let p1 = ax.any_orthonormal_vector();
                (p1 * l3 + ax.cross(p1) * l4) / h
            }
            _ => DVec3::ZERO,
        };
        let inv = fb.rotation.inverse();
        JointLoad { force: inv * force, moment: inv * moment }
    }

    /// Stresses for joints holding members; members past their ultimate strength break.
    pub(crate) fn break_members(&mut self) {
        let mut broken = Vec::new();
        for (ji, j) in self.joints.iter_mut().enumerate() {
            if j.place == JointPlace::Broken {
                continue;
            }
            if let Some(m) = j.desc.member {
                let stress = m.section.stress(&j.load, &m.material);
                j.stress = Some(stress);
                if stress.utilisation >= 1.0 {
                    broken.push(ji);
                }
            }
        }
        for ji in broken {
            self.break_joint(ji);
        }
    }
}

/// A tree joint's load in its child-side frame, from the transmitted spatial force.
fn tree_joint_load(t: &Tree, link: usize, h: f64) -> JointLoad {
    let (Some(l), Some(frame)) = (t.links.get(link), t.joint_frame(link)) else { return JointLoad::default() };
    let f = l.dyn_.dv;
    let p = frame.position - l.dyn_.at;
    let moment = f.ang - p.cross(f.lin);
    let inv = frame.rotation.inverse();
    let mut load = JointLoad { force: inv * f.lin, moment: inv * moment };
    // The axial component carries every generalized force on the joint; a gear mesh's is not the bearing's.
    let mesh = l.dyn_.mesh_impulse.x / h;
    match l.joint.map(|(_, d)| d.kind) {
        Some(JointKind::Hinge { .. }) => load.moment.x -= mesh,
        Some(JointKind::Slider { .. }) => load.force.x -= mesh,
        _ => {}
    }
    load
}

impl Tree {
    /// Re-runs the bias and acceleration passes with the substep's constraint impulses as forces and stores each
    /// joint's transmitted force in the link's `dv` scratch.
    pub(crate) fn transmitted_forces(&mut self, h: f64) {
        use crate::articulation::{u_mul, ut};
        for l in &mut self.links {
            l.dyn_.sp = l.dyn_.pa1 - l.dyn_.impulse * (1.0 / h);
        }
        for i in (0..self.links.len()).rev() {
            let Some(link) = self.links.get_mut(i) else { continue };
            let (parent, at) = (link.parent, link.dyn_.at);
            let dy = &mut link.dyn_;
            dy.su = dy.tau + dy.joint_impulse * (1.0 / h) - ut(&dy.s, dy.sp);
            let projected_c = dy.ia.mul_motion(dy.c) - u_mul(&dy.u, dy.dinv * ut(&dy.u, dy.c));
            let up = dy.sp + projected_c + u_mul(&dy.u, dy.dinv * dy.su);
            if let Parent::Link(p) = parent
                && let Some(pl) = self.links.get_mut(p)
            {
                pl.dyn_.sp += up.shift_force(at - pl.dyn_.at);
            }
        }
        let a_root = match self.links.first() {
            Some(r) if r.parent == Parent::Free => -self.root_ia_inv.mul_motion(r.dyn_.sp),
            _ => Sv::ZERO,
        };
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let a_parent = match link.parent {
                Parent::Free => a_root,
                Parent::World(_) => Sv::ZERO,
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.dyn_.a.shift_motion(link.dyn_.at - l.dyn_.at))
                }
            };
            let Some(l) = self.links.get_mut(i) else { continue };
            let dy = &mut l.dyn_;
            if l.parent == Parent::Free {
                dy.a = a_root;
            } else {
                let a1 = a_parent + dy.c;
                dy.a = a1 + u_mul(&dy.s, dy.dinv * (dy.su - ut(&dy.u, a1)));
            }
            dy.dv = dy.ia.mul_motion(dy.a) + dy.sp;
        }
    }
}
