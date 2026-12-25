//! Changing the world's structure: joining bodies into trees or loops, coupling joints, breaking joints, and
//! teleporting.

use kn_math::DVec3;

use super::api::CouplingDesc;
use super::{BodyId, JointError, World};
use kn_articulation::{CouplingEntry, JointDesc, JointEntry, JointKind, JointPlace, JointPos, Parent, Tree};
use kn_body::{Place, Pose, Sv};
use kn_structure::JointLoad;

/// Why a teleport was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TeleportError {
    /// No such body.
    NoSuchBody,
    /// The body hangs from the world through its joints; move the static body it hangs from instead.
    Anchored,
    /// The pose or a velocity is not finite.
    NotFinite,
}

/// The joint position that places a child frame `fc` (world) relative to a parent frame `fp` (world).
fn joint_position(kind: JointKind, fp: &Pose, fc: &Pose) -> JointPos {
    let rel = fp.inverse().compose(fc);
    match kind {
        JointKind::Fixed | JointKind::Pin { .. } | JointKind::Socket { .. } => JointPos::None,
        JointKind::Hinge { .. } => JointPos::Angle(kn_math::angle_about(rel.rotation, DVec3::X)),
        JointKind::Slider { .. } => JointPos::Travel(rel.position.x),
        // Normalised: a link's pose is its parent's composed with this, so any rounding left in it would be squared
        // at every link down a chain (a 200-link rope's frames stopped meeting at the 23rd link).
        JointKind::Ball => JointPos::Rot(rel.rotation.normalize()),
        // Wherever the frames stand: a bushing holds them apart by its springs (`kn-articulation`, `slide.rs`).
        JointKind::Bushing(_) => JointPos::Bushing { travel: rel.position, rot: rel.rotation.normalize() },
    }
}

/// Whether a joint's two frames meet with its bodies at the poses `parent` and `child` ([`World::frames_meet`]).
pub(super) fn meet(parent: &Pose, child: &Pose, desc: &JointDesc) -> bool {
    const GAP: f64 = 1e-3;
    const TURN: f64 = 1e-3;
    let fp = parent.compose(&Pose::new(desc.anchor_parent, desc.frame_parent));
    let fc = child.compose(&Pose::new(desc.anchor_child, desc.frame_child));
    let (gap, axis) = (fc.position - fp.position, fp.rotation * DVec3::X);
    let axis_turn = kn_math::rotation_vector(kn_math::DQuat::from_rotation_arc(axis, fc.rotation * DVec3::X));
    let turn = kn_math::rotation_vector(fp.rotation.inverse() * fc.rotation);
    match desc.kind {
        JointKind::Ball => gap.length() <= GAP,
        JointKind::Pin { clearance } => {
            gap.length() <= kn_math::det::max(clearance.value(), GAP) && axis_turn.length() <= TURN
        }
        JointKind::Socket { clearance } => gap.length() <= kn_math::det::max(clearance.value(), GAP),
        // A bushing's springs take any offset: joined apart, it starts loaded.
        JointKind::Bushing(_) => true,
        JointKind::Hinge { .. } => gap.length() <= GAP && axis_turn.length() <= TURN,
        JointKind::Fixed => gap.length() <= GAP && turn.length() <= TURN,
        JointKind::Slider { .. } => (gap - axis * gap.dot(axis)).length() <= GAP && turn.length() <= TURN,
    }
}

impl World {
    /// A moving body's own mass, kg, welded to others or not (none for a static or removed body).
    pub(crate) fn link_mass(&self, body: usize) -> Option<f64> {
        let own = self.body_export(body);
        (!own.fixed).then(|| own.mass + self.shifted.get(&body).map_or(0.0, |l| l.mass))
    }

    pub(crate) fn join(&mut self, parent: usize, child: usize, desc: &JointDesc) -> Result<usize, JointError> {
        // The trees as links a body, merged again before the next step (`composite.rs`).
        self.explode_of(parent);
        self.explode_of(child);
        let joined = self.join_links(parent, child, desc, None);
        for body in [parent, child] {
            if let Some(t) = self.tree_of(body) {
                self.mark_unmerged(t);
            }
        }
        joined
    }

    /// Makes joint `ji`, broken, again, between `bodies` as `desc` has it.
    pub(super) fn rejoin(
        &mut self,
        ji: usize,
        (parent, child): (usize, usize),
        desc: &JointDesc,
    ) -> Result<usize, JointError> {
        self.explode_of(parent);
        self.explode_of(child);
        let joined = self.join_links(parent, child, desc, Some(ji));
        for body in [parent, child] {
            if let Some(t) = self.tree_of(body) {
                self.mark_unmerged(t);
            }
        }
        joined
    }

    /// Joins two bodies on links of their own, as a new joint or as joint `again`, broken, made anew.
    fn join_links(
        &mut self,
        parent: usize,
        child: usize,
        desc: &JointDesc,
        again: Option<usize>,
    ) -> Result<usize, JointError> {
        let (Some(pp), Some(cp)) = (self.bodies.get(parent).map(|b| b.place), self.bodies.get(child).map(|b| b.place))
        else {
            return Err(JointError::NoSuchBody);
        };
        let (parent, child, desc) = match (pp, cp) {
            (Place::Removed, _) | (_, Place::Removed) => return Err(JointError::NoSuchBody),
            (Place::Static(_), Place::Static(_)) => return Err(JointError::BothStatic),
            (_, Place::Static(_)) => (child, parent, desc.reversed()),
            _ => (parent, child, *desc),
        };
        let desc = JointDesc {
            frame_parent: desc.frame_parent.normalize(),
            frame_child: desc.frame_child.normalize(),
            ..desc
        };
        if !self.frames_meet(parent, child, &desc) {
            return Err(JointError::FramesApart);
        }
        if let (Some(a), Some(b)) = (self.link_mass(parent), self.link_mass(child))
            && !crate::limits::ratio_allowed(a, b)
        {
            return Err(JointError::MassRatio);
        }
        let id = again.unwrap_or_else(|| self.next_joint());
        let graft = match self.bodies.get(child).map(|b| b.place) {
            // A joint with play is held by rows of its own, never in the tree (`loose.rs`).
            _ if desc.kind.clearance().is_some() => None,
            Some(Place::Link { tree, link: 0 }) => {
                let free = self.trees.get(tree).is_some_and(Tree::is_free);
                let other = self.tree_of(parent) != Some(tree);
                (free && other).then_some(tree)
            }
            _ => None,
        };
        // One that works through its coordinate has a plain joint of its loop cut in its place (`closing.rs`).
        let graft = graft.or_else(|| Self::needs_coordinate(&desc).then(|| self.make_root(parent, child)).flatten());
        let place = match graft {
            Some(tree) => self.graft(parent, tree, id, &desc),
            // Nor has a row its stops or its spring; a bushing's would be six soft rows, the loop its joint is made to
            // replace (`slide.rs`).
            None if Self::needs_coordinate(&desc) => {
                return Err(JointError::LoopKindUnsupported);
            }
            None => JointPlace::Loop,
        };
        let entry = JointEntry {
            desc,
            parent,
            child,
            place,
            load: JointLoad::default(),
            stress: None,
            lambda: [0.0; 6],
            lambda_step: 0.0,
            before: [0.0; 6],
            persist: false,
            held: [0.0; 2],
            turned: kn_math::DQuat::IDENTITY,
            let_go: 0.0,
            slid: [false; 3],
            drive: 0.0,
            drive_damping: 0.0,
        };
        let id = match again.and_then(|j| self.joints.get_mut(j)) {
            Some(j) => {
                *j = entry;
                id
            }
            None => self.put_joint(entry),
        };
        let pair = (parent.min(child), parent.max(child));
        if let Err(at) = self.jointed.binary_search(&pair) {
            self.jointed.insert(at, pair);
        }
        self.contacts.retain(|a, b| (a, b) != pair);
        self.wake_joint(id);
        Ok(id)
    }

    /// Whether a joint's two frames meet where the bodies stand: the same point (a slider's may differ along its
    /// axis) and the same axis (the same orientation for a fixed joint or a slider).
    pub(super) fn frames_meet(&self, parent: usize, child: usize, desc: &JointDesc) -> bool {
        meet(&self.pose_of(parent), &self.pose_of(child), desc)
    }

    /// Hangs the free tree `child_tree` (its root is the child body) from `parent` with joint `id`.
    pub(super) fn graft(&mut self, parent: usize, child_tree: usize, id: usize, desc: &JointDesc) -> JointPlace {
        // A tree that slept as the last step was solved, moved into one that was awake: its links would read as awake
        // then, and keep the impulses solved against them as walls (`step.rs`, `forget_walls`; the round 12 review,
        // finding 5: a light box grafted from sleep under a plank left at 178 m/s). Forgotten here, as a split's are.
        if self.slept.get(child_tree) == Some(&true) {
            let moved: Vec<usize> =
                self.trees.get(child_tree).map(|t| t.links.iter().map(|l| l.body).collect()).unwrap_or_default();
            self.forget_walls_of(&moved);
        }
        let pose = self.pose_of(parent);
        let fp = pose.compose(&Pose::new(desc.anchor_parent, desc.frame_parent));
        let target = match self.bodies.get(parent).map(|b| b.place) {
            Some(Place::Link { tree, link }) => Some((tree, link)),
            _ => None,
        };
        // Every link's momentum as it moves now, in the joined tree's order: the parent's tree's links, then the
        // child's (the round 19 review, finding 3).
        let momenta: Vec<kn_body::Sv> = target
            .and_then(|(t, _)| self.trees.get(t))
            .into_iter()
            .chain(self.trees.get(child_tree))
            .flat_map(|t| t.links.iter().map(kn_articulation::Link::momentum))
            .collect();
        let (pv, pw) = self.velocity_of(parent);
        let mut moved = self.trees.get_mut(child_tree).map(|t| core::mem::take(&mut t.links)).unwrap_or_default();
        let (cw, cv) = self.trees.get(child_tree).map_or((DVec3::ZERO, DVec3::ZERO), |t| (t.root_w, t.root_v));
        // The emptied tree keeps its index and nothing else: left awake with its free root's motion, it was read as a
        // body turning that fast, and the first step after a spinning wheel was hinged on split (round 14).
        if let Some(t) = self.trees.get_mut(child_tree) {
            kn_articulation::sleep(t);
        }
        let offset = target.and_then(|(t, _)| self.trees.get(t)).map_or(0, |t| t.links.len());
        if let Some(root) = moved.first_mut() {
            let fc = root.pose.compose(&Pose::new(desc.anchor_child, desc.frame_child));
            root.q = joint_position(desc.kind, &fp, &fc);
            // The two bodies' relative motion along the joint: where the join starts its rates from.
            let axis = fp.rotation * DVec3::X;
            let rel_w = cw - pw;
            let rel_v = cv + cw.cross(fc.position - root.pose.position) - (pv + pw.cross(fc.position - pose.position));
            root.qd = match desc.kind {
                JointKind::Fixed | JointKind::Pin { .. } | JointKind::Socket { .. } => DVec3::ZERO,
                JointKind::Hinge { .. } => DVec3::new(rel_w.dot(axis), 0.0, 0.0),
                JointKind::Slider { .. } => DVec3::new(rel_v.dot(axis), 0.0, 0.0),
                JointKind::Ball | JointKind::Bushing(_) => rel_w,
            };
            // A bushing's slide moves its frame with the child's point there relative to the parent's.
            root.slide =
                matches!(desc.kind, JointKind::Bushing(_)).then(|| Box::new(kn_articulation::Slide::moving(rel_v)));
            root.joint = Some((id, *desc));
            // What it was lent for the joint it hung from before is no part of this one (`kn-articulation`, `stiff.rs`).
            (root.dyn_.geometric, root.dyn_.still, root.dyn_.loop_design) = (0.0, 0.0, 0.0);
            root.parent = match (target, self.bodies.get(parent).map(|b| b.place)) {
                (Some((_, link)), _) => Parent::Link(link),
                (None, Some(Place::Static(s))) => Parent::World(s),
                _ => Parent::Free,
            };
        }
        for l in moved.iter_mut().skip(1) {
            if let Parent::Link(p) = l.parent {
                l.parent = Parent::Link(p + offset);
            }
        }
        let tree = match target {
            Some((t, _)) => {
                if let Some(tt) = self.trees.get_mut(t) {
                    tt.links.append(&mut moved);
                }
                t
            }
            None => {
                if let Some(tt) = self.trees.get_mut(child_tree) {
                    tt.links = moved;
                    tt.root_w = DVec3::ZERO;
                    tt.root_v = DVec3::ZERO;
                }
                child_tree
            }
        };
        self.reindex(tree);
        // Joining is an impact through the new joint: the joined tree takes the motion its joints allow closest to
        // the links' momenta, which keeps their linear momentum where nothing outside holds it and cannot raise their
        // energy, and keeps their angular momentum about every point when the frames meet exactly. The child stands
        // where the joint puts it, up to 1 mm from where its momentum was read (`frames_meet`), which moves the
        // angular momentum by up to `d × p`; carried to the moved centre as a spin, it raised the energy (the round
        // 20 review, finding 8; decisions §37). Its joint's rate from the two bodies' relative velocity alone kept the child's
        // motion along the joint and dropped the rest, and the first step's momentum was read from velocities the
        // join had discarded: two spheres hinged while one moved at 1 m/s went on with twice its momentum.
        if let Some(t) = self.trees.get_mut(tree) {
            t.forward_kinematics(&self.statics);
            t.take_momenta(&self.statics, &momenta);
        }
        if target.is_some() {
            self.free_tree(child_tree);
        }
        let link = if target.is_some() { offset } else { 0 };
        JointPlace::Tree { tree, link }
    }

    pub(crate) fn couple(&mut self, desc: &CouplingDesc) -> Result<usize, JointError> {
        // Two or three terms, each ratio finite and not zero: a ratio of infinity once kept a NaN rest for good.
        if !(2..=3).contains(&desc.terms.len()) || desc.terms.iter().any(|t| !t.1.is_finite() || t.1 == 0.0) {
            return Err(JointError::BadCouplingTerms);
        }
        let mut rest = 0.0;
        let mut terms = Vec::new();
        for &(joint, ratio) in &desc.terms {
            self.seat(self.joint_at(joint));
            let j = self.joints.get(self.joint_at(joint)).ok_or(JointError::NotCouplable)?;
            let JointPlace::Tree { tree, link } = j.place else { return Err(JointError::NotCouplable) };
            let q = match self.trees.get(tree).and_then(|t| t.links.get(link)).map(|l| l.q) {
                Some(JointPos::Angle(q) | JointPos::Travel(q)) => q,
                _ => return Err(JointError::NotCouplable),
            };
            rest += ratio * q;
            terms.push((self.joint_at(joint), ratio));
        }
        self.couplings.push(CouplingEntry { terms, rest, lambda: 0.0, let_go: 0.0, load: 0.0, compliant: None });
        Ok(self.couplings.len() - 1)
    }

    /// Wakes the trees a joint touches.
    pub(crate) fn wake_joint(&mut self, joint: usize) {
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        let Some(j) = self.joints.get(joint) else { return };
        for body in [j.parent, j.child] {
            if let Some(t) = self.tree_of(body).and_then(|t| self.trees.get_mut(t)) {
                t.asleep = false;
                t.still_time = 0.0;
                t.poked = true;
            }
        }
    }

    /// Breaks a joint: a loop joint stops acting; a tree joint's child subtree becomes a free tree of its own,
    /// keeping its motion.
    pub(crate) fn break_joint(&mut self, joint: usize) {
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.yielding.remove(&joint);
        self.bearings.remove(&joint);
        self.drop_ball_stops(joint);
        self.folding.remove(&joint);
        // On links a body: a weld inside a composite is a tree joint again (`composite.rs`).
        if let Some(j) = self.joints.get(joint) {
            let child = j.child;
            self.explode_of(child);
        }
        let Some(j) = self.joints.get(joint) else { return };
        let (place, pair) = (j.place, (j.parent.min(j.child), j.parent.max(j.child)));
        self.drop_lock(joint);
        if let Ok(at) = self.jointed.binary_search(&pair) {
            self.jointed.remove(at);
        }
        if let Some(j) = self.joints.get_mut(joint) {
            j.place = JointPlace::Broken;
            j.lambda = [0.0; 6];
            j.before = [0.0; 6];
        }
        // A coupling with a broken term holds nothing (its row is not built), so its kept impulse goes with it: held
        // on the surviving shafts, it drove them every step (round 13 review, finding 6).
        for c in self.couplings.iter_mut().filter(|c| c.terms.iter().any(|&(j, _)| j == joint)) {
            c.lambda = 0.0;
            c.load = 0.0;
        }
        if let JointPlace::Tree { tree, link } = place {
            self.split(tree, link);
        }
    }

    /// Cuts link `cut` and its descendants out of `tree` into a new free tree.
    pub(super) fn split(&mut self, tree: usize, cut: usize) {
        let Some(t) = self.trees.get_mut(tree) else { return };
        t.asleep = false;
        t.still_time = 0.0;
        t.poked = true;
        let mut inside = vec![false; t.links.len()];
        for i in 0..t.links.len() {
            let parent_inside = match t.links.get(i).map(|l| l.parent) {
                Some(Parent::Link(p)) => inside.get(p).copied().unwrap_or(false),
                _ => false,
            };
            if let Some(slot) = inside.get_mut(i) {
                *slot = i == cut || parent_inside;
            }
        }
        let (w, v) =
            t.links.get(cut).map_or((DVec3::ZERO, DVec3::ZERO), |l| (l.v.ang, t.point_velocity(cut, l.pose.position)));
        let old = core::mem::take(&mut t.links);
        let (mut keep, mut out) = (Vec::new(), Vec::new());
        let mut map = vec![0usize; old.len()];
        for (i, l) in old.into_iter().enumerate() {
            let side = if inside.get(i).copied().unwrap_or(false) { &mut out } else { &mut keep };
            if let Some(m) = map.get_mut(i) {
                *m = side.len();
            }
            side.push(l);
        }
        for l in keep.iter_mut().chain(out.iter_mut()) {
            if let Parent::Link(p) = l.parent {
                l.parent = Parent::Link(map.get(p).copied().unwrap_or(0));
            }
        }
        if let Some(root) = out.first_mut() {
            root.parent = Parent::Free;
            root.joint = None;
            root.q = JointPos::None;
            root.qd = DVec3::ZERO;
            root.slide = None;
        }
        t.links = keep;
        let mut fresh = Tree { links: out, root_w: w, root_v: v, ..Tree::default() };
        fresh.root_sv = Sv::new(w, v);
        let new = self.put_tree(fresh);
        // The cut part slept, or not, as its tree did when the last step was solved: a part cut from a sleeping tree
        // and read as never having slept kept the impulses solved against it as a wall (`step.rs`, `forget_walls`;
        // the round 11b review, finding 4). Trees added since that step read as awake then, which forgets nothing of
        // theirs: they have kept no impulse.
        if let Some(&slept) = self.slept.get(tree) {
            if self.slept.len() <= new {
                self.slept.resize(new + 1, false);
            }
            if let Some(s) = self.slept.get_mut(new) {
                *s = slept;
            }
        }
        self.reindex(tree);
        self.reindex(new);
        self.forget_impulses_of(&[tree, new]);
        self.mark_unmerged(tree);
        self.mark_unmerged(new);
        // Cut at its root, from the ground, the old tree is left empty.
        self.free_tree(tree);
    }

    /// Moves a body, and the whole free tree it belongs to, rigidly to `pose` with the given velocities (m/s,
    /// rad/s; joints come to rest relative to each other), and resets every history that depends on its state:
    /// contact warm starts, joint and coupling impulses, loads, stresses and sleep timers. A static body is simply
    /// moved. This is the only way to set a body's state from outside the solver.
    ///
    /// # Errors
    ///
    /// No such body, or a body hanging from the world through its joints.
    pub fn teleport(
        &mut self,
        body: BodyId,
        pose: Pose,
        velocity: DVec3,
        angular_velocity: DVec3,
    ) -> Result<(), TeleportError> {
        let bi = self.at(body);
        if !(pose.position.is_finite() && pose.rotation.is_finite() && velocity.is_finite())
            || !angular_velocity.is_finite()
        {
            return Err(TeleportError::NotFinite);
        }
        let pose = Pose::new(pose.position, pose.rotation.normalize());
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.explode_of(bi);
        let place = self.bodies.get(bi).map(|b| b.place).ok_or(TeleportError::NoSuchBody)?;
        let moved: Vec<usize> = match place {
            Place::Removed => return Err(TeleportError::NoSuchBody),
            Place::Static(s) => {
                if let Some(p) = self.statics.get_mut(s) {
                    *p = pose;
                }
                self.wake_beside(bi);
                vec![bi]
            }
            Place::Link { tree, link } => {
                let t = self.trees.get_mut(tree).ok_or(TeleportError::NoSuchBody)?;
                if !t.is_free() {
                    return Err(TeleportError::Anchored);
                }
                let current = t.links.get(link).map_or(Pose::IDENTITY, |l| l.pose);
                let shift = pose.compose(&current.inverse());
                if let Some(root) = t.links.first_mut() {
                    root.pose = shift.compose(&root.pose);
                    root.pose.rotation = root.pose.rotation.normalize();
                }
                let centre = t.links.first().map_or(DVec3::ZERO, |r| r.pose.position);
                t.root_w = angular_velocity;
                t.root_v = velocity + angular_velocity.cross(centre - pose.position);
                t.root_sv = Sv::new(t.root_w, t.root_v);
                t.asleep = false;
                t.still_time = 0.0;
                t.poked = true;
                for l in &mut t.links {
                    l.qd = DVec3::ZERO;
                    l.force = DVec3::ZERO;
                    l.torque = DVec3::ZERO;
                    // The armature and the loops' design it came from belong to the machine, not to where it stands:
                    // kept, as every other edit keeps them (the safety audit, R7: a teleport alone reset them).
                    let kn_articulation::LinkDynamics { geometric, armed, still, loop_design, .. } = l.dyn_;
                    l.dyn_ =
                        kn_articulation::LinkDynamics { geometric, armed, still, loop_design, ..Default::default() };
                }
                t.forward_kinematics(&self.statics);
                t.sync_velocities(&self.statics);
                t.links.iter().map(|l| l.body).collect()
            }
        };
        self.forget(&moved);
        self.moves += 1;
        Ok(())
    }

    /// Clears the kept impulses of every joint with a link in one of these trees, and of the couplings on them, after
    /// a split.
    ///
    /// A kept impulse is the answer of the rows for the system they were solved in, and it is held through the next
    /// free motion as a force (`kn-constraint`, `held.rs`) and warm-starts the rows on the prediction that the system
    /// is the same (Catto, "Iterative Dynamics with Temporal Coherence", GDC 2005: warm starting rests on temporal
    /// coherence). A split breaks that prediction for both parts: each joint's articulated inertia changes with the
    /// links cut away (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 7.2), most for the cut part, whose
    /// root goes from carried to free. A slider's stop struck at 2.5 m/s in the step its weld broke kept the impulse
    /// that stopped a 25 kg cylinder against the rest of the chain; held whole on the freed part, it pushed its 10.7 g
    /// root plate, threw the part at 840 m/s in one substep and gained 8 MJ (#43, fuzz seed 100012). Cleared, the rows
    /// solve each part afresh from its next substep, as for a new joint.
    fn forget_impulses_of(&mut self, trees: &[usize]) {
        let in_trees = |b: usize, bodies: &[kn_body::BodyEntry]| matches!(bodies.get(b).map(|b| b.place), Some(Place::Link { tree, .. }) if trees.contains(&tree));
        let mut touched = Vec::new();
        for (ji, j) in self.joints.iter_mut().enumerate() {
            if in_trees(j.parent, &self.bodies) || in_trees(j.child, &self.bodies) {
                j.lambda = [0.0; 6];
                j.before = [0.0; 6];
                touched.push(ji);
            }
        }
        for c in self.couplings.iter_mut().filter(|c| c.terms.iter().any(|(j, _)| touched.contains(j))) {
            c.lambda = 0.0;
        }
        let bodies: Vec<usize> = (0..self.bodies.len()).filter(|&b| in_trees(b, &self.bodies)).collect();
        self.forget_externals(&bodies, &touched);
    }

    /// Clears every history involving these bodies.
    fn forget(&mut self, bodies: &[usize]) {
        self.drop_contacts(|a, b| !bodies.contains(&a) && !bodies.contains(&b));
        let mut touched = Vec::new();
        for (ji, j) in self.joints.iter_mut().enumerate() {
            if bodies.contains(&j.parent) || bodies.contains(&j.child) {
                j.lambda = [0.0; 6];
                j.before = [0.0; 6];
                j.load = JointLoad::default();
                j.stress = None;
                touched.push(ji);
            }
        }
        for c in &mut self.couplings {
            if c.terms.iter().any(|(j, _)| touched.contains(j)) {
                c.lambda = 0.0;
                c.load = 0.0;
            }
        }
        for r in &mut self.ropes {
            if bodies.iter().any(|&b| r.touches(b)) {
                r.forget();
            }
        }
        self.forget_externals(bodies, &touched);
    }

    /// A body's centre-of-mass velocity and angular velocity.
    pub(crate) fn velocity_of(&self, body: usize) -> (DVec3, DVec3) {
        let centre = self.pose_of(body).position;
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, link }) => self.trees.get(tree).map_or((DVec3::ZERO, DVec3::ZERO), |t| {
                t.links.get(link).map_or((DVec3::ZERO, DVec3::ZERO), |l| (t.point_velocity(link, centre), l.v.ang))
            }),
            _ => (DVec3::ZERO, DVec3::ZERO),
        }
    }
}
