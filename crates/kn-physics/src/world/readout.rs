//! The joint-load readout and breaking.
//!
//! A tree joint's load is the force its parent transmits into the child's subtree, `f = Iᴬ a + pᴬ` (Featherstone
//! 2008, section 7.3), from the last substep's articulated-body quantities with that substep's constraint impulses
//! (contacts, limits, couplings) included as forces. A loop joint's load is its rows' impulses over the substep.
//! Both are the solver's own forces: nothing is differentiated, so a teleport cannot show up as a load.

use kn_math::DVec3;

use super::World;
use kn_articulation::{JointKind, JointPlace, Tree};
use kn_body::Pose;
use kn_structure::JointLoad;

impl World {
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
