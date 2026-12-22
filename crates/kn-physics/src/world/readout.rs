//! The joint-load readout and breaking.
//!
//! A tree joint's load is the force its parent transmits into the child's subtree, `f = Iᴬ a + pᴬ` (Featherstone
//! 2008, section 7.3), from the last substep's articulated-body quantities with that substep's constraint impulses
//! (contacts, limits, couplings) included as forces. A loop joint's load is its rows' impulses over the substep.
//! Both are the solver's own forces: nothing is differentiated, so a teleport cannot show up as a load.

use kn_math::DVec3;
use rayon::prelude::*;

use super::World;
use kn_articulation::{JointEntry, JointKind, JointPlace, Tree};
use kn_body::Pose;
use kn_structure::JointLoad;

impl World {
    /// The world's size as its solvers see it: its moving rigid parts, every dynamic body with those welded together
    /// counted once (a part welded to a static body does not move), and its real joints, every unbroken joint that is
    /// not a weld. Welded members add no degree of freedom and, rigid in one tree, no rows: scene A's welded lattice
    /// jib was 360 of its 532 bodies and one rigid lump (decisions §26).
    #[must_use]
    pub fn moving_parts(&self) -> (usize, usize) {
        let mut sets = kn_math::UnionFind::new(self.bodies.len());
        let mut real = 0;
        for j in self.joints.iter().filter(|j| j.place != kn_articulation::JointPlace::Broken) {
            if matches!(j.desc.kind, kn_articulation::JointKind::Fixed) {
                sets.join(j.parent, j.child);
            } else {
                real += 1;
            }
        }
        let mut held = vec![false; self.bodies.len()];
        for (i, b) in self.bodies.iter().enumerate() {
            if let kn_body::Place::Static(_) = b.place
                && let Some(h) = held.get_mut(sets.find(i))
            {
                *h = true;
            }
        }
        let mut counted = vec![false; self.bodies.len()];
        let mut parts = 0;
        for (i, b) in self.bodies.iter().enumerate() {
            let root = sets.find(i);
            if matches!(b.place, kn_body::Place::Link { .. })
                && !held.get(root).copied().unwrap_or(true)
                && let Some(c) = counted.get_mut(root)
                && !*c
            {
                *c = true;
                parts += 1;
            }
        }
        (parts, real)
    }

    /// Every joint's and coupling's load from the last substep.
    pub(crate) fn read_loads(&mut self, h: f64) {
        // Every awake tree that is not a lone body (which has no joint to load), each on its own: side by side.
        general_awake(&mut self.trees, &self.lone.general_trees).into_par_iter().for_each(|t| t.transmitted_forces(h));
        for t in self.trees.iter_mut().filter(|t| t.rigid && !t.asleep && t.is_fixed_world()) {
            t.transmitted_forces(h);
        }
        // Each joint's load reads the trees and bodies alone, so update in place side by side with zero allocation.
        let (trees, bodies, statics, joints) = (&self.trees, &self.bodies, &self.statics, &mut self.joints);
        joints.par_iter_mut().with_min_len(JOINTS_A_TASK).for_each(|j| match j.place {
            JointPlace::Tree { tree, link } => {
                if let Some(t) = trees.get(tree).filter(|t| !t.asleep) {
                    j.load = tree_joint_load(t, link, h);
                }
            }
            // A loop joint on a sleeping tree keeps its load as a tree joint does: a welded frame's loop shares
            // (`shares.rs`) are solved only while it is awake.
            JointPlace::Loop if awake(bodies, trees, j.parent) && awake(bodies, trees, j.child) => {
                j.load = loop_joint_load(j, bodies, statics, trees, h);
            }
            _ => {}
        });
        for (j, load) in if self.has_riders { self.welded_loads(h) } else { Vec::new() } {
            if let Some(e) = self.joints.get_mut(j) {
                e.load = load;
            }
        }
        for c in &mut self.couplings {
            c.load = c.lambda / h;
        }
    }
}

/// Whether a body is on an awake tree, or is not on a tree (a static body).
fn awake(bodies: &[kn_body::BodyEntry], trees: &[Tree], body: usize) -> bool {
    match bodies.get(body).map(|b| b.place) {
        Some(kn_body::Place::Link { tree, .. }) => trees.get(tree).is_some_and(|t| !t.asleep),
        _ => true,
    }
}

fn loop_joint_load(
    j: &JointEntry,
    bodies: &[kn_body::BodyEntry],
    statics: &[Pose],
    trees: &[Tree],
    h: f64,
) -> JointLoad {
    let pa = kn_constraint::pose_of(bodies, statics, trees, j.parent);
    let pb = kn_constraint::pose_of(bodies, statics, trees, j.child);
    let fa = pa.compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
    let fb = pb.compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
    let [l0, l1, l2, l3, l4, l5] = j.lambda;
    let force = (DVec3::X * l0 + DVec3::Y * l1 + DVec3::Z * l2) / h;
    let moment = match j.desc.kind {
        JointKind::Fixed => (DVec3::X * l3 + DVec3::Y * l4 + DVec3::Z * l5) / h,
        JointKind::Hinge { .. } | JointKind::Pin { .. } => {
            let ax = fa.rotation * DVec3::X;
            let p1 = ax.any_orthonormal_vector();
            (p1 * l3 + ax.cross(p1) * l4 + ax * l5) / h
        }
        // Its dry friction's.
        JointKind::Ball | JointKind::Socket { .. } => (DVec3::X * l3 + DVec3::Y * l4 + DVec3::Z * l5) / h,
        _ => DVec3::ZERO,
    };
    let inv = fb.rotation.inverse();
    JointLoad { force: inv * force, moment: inv * moment }
}

/// The awake trees the general solver takes (`general`, sorted), in index order: what a pass over the general
/// solver's trees works on, gathered so the pass is split over them alone. Split over every tree of the world, scene
/// A's two machines among 607 trees were some forty tasks of 16 trees, nearly all of them lone bodies
/// the pass skips, and the readout ran 1.5 times slower on five threads than on one (spike `achain`).
pub(super) fn general_awake<'t>(trees: &'t mut [Tree], general: &[usize]) -> Vec<&'t mut Tree> {
    let mut out = Vec::with_capacity(general.len());
    let mut wanted = general.iter().copied().peekable();
    for (ti, t) in trees.iter_mut().enumerate() {
        while wanted.next_if(|&g| g < ti).is_some() {}
        if wanted.next_if_eq(&ti).is_some() && !t.asleep {
            out.push(t);
        }
    }
    out
}
/// Joints per task for in-place joint-load readout.
const JOINTS_A_TASK: usize = 256;

impl World {
    /// Each tree, whether the general solver steps it (not a lone body, which the packed solver keeps).
    pub(super) fn general_mask(&self) -> Vec<bool> {
        let mut general = vec![false; self.trees.len()];
        for &ti in &self.lone.general_trees {
            if let Some(g) = general.get_mut(ti) {
                *g = true;
            }
        }
        general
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
