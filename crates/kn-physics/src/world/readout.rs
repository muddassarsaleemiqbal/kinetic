//! The joint-load readout and breaking.
//!
//! A tree joint's load is the force its parent transmits into the child's subtree, `f = Iᴬ a + pᴬ` (Featherstone
//! 2008, section 7.3), from the last substep's articulated-body quantities with that substep's constraint impulses
//! (contacts, limits, couplings) included as forces. A loop joint's load is its rows' impulses over the substep.
//! Both are the solver's own forces: nothing is differentiated, so a teleport cannot show up as a load.

use kn_math::DVec3;
use rayon::prelude::*;

use super::World;
use kn_articulation::{JointKind, JointPlace, Tree};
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
        let general = self.general_mask();
        self.trees.par_iter_mut().zip(&general).with_min_len(TREES_A_TASK).for_each(|(t, &g)| {
            if g && !t.asleep {
                t.transmitted_forces(h);
            }
        });
        // Each joint's load reads the trees alone, so they are found side by side and kept in order.
        let world: &Self = self;
        let loads: Vec<Option<JointLoad>> = (0..world.joints.len())
            .into_par_iter()
            .with_min_len(JOINTS_A_TASK)
            .map(|ji| match world.joints.get(ji).map(|j| j.place) {
                Some(JointPlace::Tree { tree, link }) => {
                    world.trees.get(tree).filter(|t| !t.asleep).map(|t| tree_joint_load(t, link, h))
                }
                Some(JointPlace::Loop) => Some(world.loop_load(ji, h)),
                _ => None,
            })
            .collect();
        for (j, load) in self.joints.iter_mut().zip(loads) {
            if let Some(load) = load {
                j.load = load;
            }
        }
        for (j, load) in if self.has_riders { self.welded_loads(h) } else { Vec::new() } {
            if let Some(e) = self.joints.get_mut(j) {
                e.load = load;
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

    /// Stresses for joints holding members; of the members past their ultimate strength, the worst of each load path
    /// breaks, and the rest of that path wait for the next step's solve, which carries the loads by the paths left
    /// (event to event: `docs/research/prevalidate-damage-wear.md` §3.2). Breaking every member past ultimate at once
    /// broke those whose load path the first break had already cut: a 10-bar welded chain pushed at its tip to 1.5
    /// times its root's ultimate lost three welds in one step, where it loses its root's alone; a crack front still
    /// runs, a weld a step. The worst is the highest utilisation, ties to the lower joint: the same at any thread
    /// count. At most [`BREAKS_A_STEP`] break in a step; the rest wait, worst first.
    pub(crate) fn break_members(&mut self) {
        // (utilisation, joint) of every member past ultimate.
        let mut over: Vec<(f64, usize)> = Vec::new();
        for (ji, j) in self.joints.iter_mut().enumerate() {
            if j.place == JointPlace::Broken {
                continue;
            }
            if let Some(m) = j.desc.member {
                let stress = m.section.stress(&j.load, &m.material);
                j.stress = Some(stress);
                if stress.utilisation >= 1.0 {
                    over.push((stress.utilisation, ji));
                }
            }
        }
        if over.is_empty() {
            return;
        }
        over.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        // A weld past ultimate inside a composite: its tree on links a body, so its welds are tree joints again and
        // their paths are read as below (`composite.rs`). Merged again before the next step.
        for &(_, ji) in &over {
            if let Some(JointPlace::Welded { tree, .. }) = self.joints.get(ji).map(|j| j.place) {
                self.explode(tree);
                self.mark_unmerged(tree);
            }
        }
        // Trees a loop joint touches: a cut anywhere in one changes how its loops share the load.
        let mut looped = vec![false; self.trees.len()];
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            for t in [self.tree_of(j.parent), self.tree_of(j.child)].into_iter().flatten() {
                if let Some(slot) = looped.get_mut(t) {
                    *slot = true;
                }
            }
        }
        // The cuts made, each its tree and link (`None`: the whole tree waits).
        let mut cut: Vec<(usize, Option<usize>)> = Vec::new();
        let mut breaking = Vec::new();
        for &(_, ji) in &over {
            if breaking.len() == BREAKS_A_STEP {
                break;
            }
            let Some(j) = self.joints.get(ji) else { continue };
            // A tree joint's tree and link; a loop's the trees of both its moving sides.
            let at: Vec<(usize, Option<usize>)> = match j.place {
                JointPlace::Tree { tree, link } => vec![(tree, Some(link))],
                _ => [self.tree_of(j.parent), self.tree_of(j.child)].into_iter().flatten().map(|t| (t, None)).collect(),
            };
            let free = at.iter().all(|&(tree, link)| {
                cut.iter().filter(|c| c.0 == tree).all(|&(_, done)| self.apart(tree, done, link, &looped))
            });
            if free {
                cut.extend(at);
                breaking.push(ji);
            }
        }
        for ji in breaking {
            self.break_joint(ji);
        }
    }

    /// Whether a cut at link `done` of `tree` leaves the load on the weld at link `link` as it was, so both may break
    /// in one step. In a tree a weld carries what its subtree puts on it (tree statics; Featherstone 2008, section
    /// 7.3), so a cut changes the loads on its path to the root and inside the part it frees; and where that path
    /// moves (a free root, or a joint that is not a weld), the cut changes how the part above accelerates and so every
    /// weld's inertial load in the tree. Two welds are apart only on separate branches whose common link is welded to
    /// the world, in a tree no loop joint shares its load with. Reading by the path to the root alone, a free chain
    /// broke two welds at once when its middle bar was the root, and one when its end bar was (the round 12 review,
    /// finding 2).
    fn apart(&self, tree: usize, done: Option<usize>, link: Option<usize>, looped: &[bool]) -> bool {
        let (Some(c), Some(l), Some(t)) = (done, link, self.trees.get(tree)) else { return false };
        if looped.get(tree).copied().unwrap_or(true) || t.above(c, l) || t.above(l, c) {
            return false;
        }
        t.common_ancestor(c, l).is_some_and(|a| t.rigid_part(a) == kn_articulation::RigidPart::World)
    }
}

/// Members broken in one step at most, the worst first; the rest wait for the next. A deterministic cap on the work
/// a collapse puts on one step (a split and a re-merge each): about 30 a 60 Hz frame, the low end of the 30 to 60 small
/// breaks a frame `docs/research/prevalidate-damage-wear.md` §1.3 finds a collapse's frame budget allows.
pub(crate) const BREAKS_A_STEP: usize = 8;

/// Trees and joints a task takes at least, in the step's end passes.
pub(super) const TREES_A_TASK: usize = 16;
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
