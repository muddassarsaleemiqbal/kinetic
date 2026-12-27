//! The world's public interface.

use kn_math::DVec3;
use kn_units::{Joules, Meters, MetersPerSecond, NewtonMeters, Newtons, Radians, RadiansPerSecond};

use kn_articulation::{JointEntry, JointPlace, JointPos, Tree};
use kn_body::{BodyEntry, Place, Pose};
use kn_constraint::{Roster, Settings};
use kn_structure::{JointLoad, Stress};

use super::{BodyId, CouplingId, JointError, JointId, World};
use crate::{Drive, Effort, JointDesc, JointMotion, Material, Shape};

/// Whether a body moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    /// Moved by forces.
    Dynamic,
    /// Never moves (the ground, a wall); it may anchor joints.
    Static,
}

/// A new body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyDesc {
    /// Its shape, centred on its centre of mass.
    pub shape: Shape,
    /// What it is made of: its mass and inertia follow from the shape and the material's density, unless `mass`
    /// gives them.
    pub material: Material,
    /// Its mass and principal inertia along its local axes, when they are not its shape's volume times its
    /// material's density: a rigid group of welded parts has the parts' summed mass and their composite inertia
    /// about its centre of mass, where its shape is centred.
    pub mass: Option<crate::MassProperties>,
    /// Where it starts.
    pub pose: Pose,
    /// Dynamic or static.
    pub kind: BodyKind,
    /// Its starting velocity, in m/s.
    pub velocity: DVec3,
    /// Its starting angular velocity, in rad/s.
    pub angular_velocity: DVec3,
}

impl BodyDesc {
    /// A dynamic body at rest.
    #[must_use]
    pub fn dynamic(shape: Shape, material: Material, pose: Pose) -> Self {
        Self {
            shape,
            material,
            mass: None,
            pose,
            kind: BodyKind::Dynamic,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::ZERO,
        }
    }

    /// The same body with its mass and inertia given (see [`BodyDesc::mass`]).
    #[must_use]
    pub fn with_mass(self, mass: crate::MassProperties) -> Self {
        Self { mass: Some(mass), ..self }
    }

    /// A static body.
    #[must_use]
    pub fn fixed(shape: Shape, material: Material, pose: Pose) -> Self {
        Self { kind: BodyKind::Static, ..Self::dynamic(shape, material, pose) }
    }
}

/// A ratio coupling between two or three one-degree-of-freedom joints (hinges or sliders):
/// `Σ ratioₖ · qₖ` stays constant, so `Σ ratioₖ · q̇ₖ = 0`.
///
/// A gear pair with `z₁` and `z₂` teeth on two hinges turning against each other is `[(j1, z₁), (j2, z₂)]`
/// (`z₁ ω₁ + z₂ ω₂ = 0`); a belt or chain, which turns both the same way, is `[(j1, r₁), (j2, -r₂)]`; a rack is
/// `[(pinion, r), (rack, -1)]`; an open differential with its side gears hinged to the housing and the carrier at
/// `c` is `[(left, 1), (right, 1), (c, -2)]` (Wilson & Sadler, *Kinematics and Dynamics of Machinery*, ch. 10).
#[derive(Clone, Debug, PartialEq)]
pub struct CouplingDesc {
    /// The terms: a joint and its ratio.
    pub terms: Vec<(JointId, f64)>,
}

impl Default for World {
    fn default() -> Self {
        Self::new(Settings::default())
    }
}

impl World {
    /// An empty world.
    #[must_use]
    pub fn new(settings: Settings) -> Self {
        let settings = settings.checked();
        let substeps_now = settings.substeps.max(1);
        Self {
            settings,
            bodies: Vec::new(),
            statics: Vec::new(),
            static_bodies: Vec::new(),
            trees: Vec::new(),
            joints: Vec::new(),
            couplings: Vec::new(),
            externals: Vec::new(),
            ropes: Vec::new(),
            rope_nodes: super::rope_nodes::RopeNodes::default(),
            contacts: kn_contact::ContactSet::default(),
            spare_contacts: kn_contact::ContactSet::default(),
            now: Vec::new(),
            awake_links: 0,
            trees_counted: 0,
            lone: kn_constraint::Lone::default(),
            broad: kn_contact::Broad::default(),
            moves: 0,
            jointed: Vec::new(),
            ignored: Vec::new(),
            parting: Vec::new(),
            groups: Vec::new(),
            layers: Vec::new(),
            steps: 0,
            substeps_now,
            contact_scale: 1.0,
            pressed: Vec::new(),
            faults: 0,
            unsettled: 0,
            impulse_step: 0.0,
            refused: 0,
            slept: Vec::new(),
            composites: true,
            unmerged: Vec::new(),
            payloads: std::collections::BTreeMap::new(),
            shifted: std::collections::BTreeMap::new(),
            added: std::collections::BTreeMap::new(),
            damping: std::collections::BTreeMap::new(),
            damped: std::collections::BTreeMap::new(),
            stood: std::collections::BTreeMap::new(),
            locks: std::collections::BTreeMap::new(),
            yielding: std::collections::BTreeMap::new(),
            bearings: std::collections::BTreeMap::new(),
            ball_stops: std::collections::BTreeMap::new(),
            folding: std::collections::BTreeMap::new(),
            has_riders: false,
            since_detect: 0,
            escape_pending: false,
            contacts_unread: false,
            sleep_unsearched: false,
            pushes: Vec::new(),
            kicks: Default::default(),
            loop_shares: None,
            apart: None,
            deferred_breaks: Vec::new(),
            sleep_steps: 0,
            since_sleep: 0.0,
            blocking_last: Vec::new(),
            reloads: Vec::new(),
            active: super::active::Active::default(),
            reload_due: None,
            planned: None,
            edits: 0,
            slots: super::slots::Slots::default(),
            cargo: Some(super::cargo::CargoState::new(super::Cargo::default())),
            machine: None,
            before: None,
            sitting: None,
            paced: super::paced::Paced::default(),
            by_ends: Vec::new(),
            asked: super::asked::Asked::default(),
        }
    }

    /// The settings.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// Adds a body.
    ///
    /// # Errors
    ///
    /// A body outside the real-world ranges ([`crate::limits`]): a part under 5 mm, or a density outside real
    /// materials'. It is not added.
    pub fn add_body(&mut self, desc: &BodyDesc) -> Result<BodyId, crate::limits::BodyError> {
        crate::limits::check_body(desc)?;
        Ok(self.put_new(desc, None))
    }

    /// Adds a body already checked, colliding as `parts` where it has several.
    pub(super) fn put_new(&mut self, desc: &BodyDesc, parts: Option<kn_geom::Parts>) -> BodyId {
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        let id = self.next_body();
        let place = match desc.kind {
            BodyKind::Static => Place::Static(self.put_static(desc.pose, id)),
            BodyKind::Dynamic => {
                let mp = desc.mass.unwrap_or_else(|| crate::MassProperties::of(&desc.shape, &desc.material));
                let inertia = DVec3::new(mp.inertia[0].value(), mp.inertia[1].value(), mp.inertia[2].value());
                let tree = Tree::single(id, desc.pose, mp.mass.value(), inertia, desc.angular_velocity, desc.velocity);
                Place::Link { tree: self.put_tree(tree), link: 0 }
            }
        };
        let mut entry = BodyEntry {
            shape: desc.shape,
            material: desc.material,
            collider: kn_geom::collider(&desc.shape),
            skin: None,
            parts: None,
            film: kn_body::Film::DRY,
            push_out: None,
            place,
            rider: None,
        };
        if let Some(parts) = parts {
            entry.set_parts(parts);
        }
        self.put_body(entry)
    }

    /// Joins `parent` and `child` with a joint. A child that is a free body becomes a link of the parent's tree;
    /// otherwise the joint closes a loop, and is held by constraint rows, or, where it needs its coordinate (a slider,
    /// stops, a spring), goes into the tree in place of a plain hinge or ball of the loop, which those rows then hold.
    ///
    /// # Errors
    ///
    /// A missing body, two static bodies, a joint that needs its coordinate closing a
    /// loop with no plain hinge or ball to cut in its place, or two moving bodies
    /// whose masses differ by more than [`crate::limits::LARGEST_MASS_RATIO`] times.
    pub fn add_joint(&mut self, parent: BodyId, child: BodyId, desc: &JointDesc) -> Result<JointId, JointError> {
        let parenti = self.at(parent);
        let childi = self.at(child);
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.join(parenti, childi, desc).map(|j| self.joint_id(j))
    }

    /// Couples two or three joints by ratios (see [`CouplingDesc`]).
    ///
    /// # Errors
    ///
    /// Fewer than two or more than three terms, or a term that is not an unbroken hinge or slider in a tree.
    pub fn add_coupling(&mut self, desc: &CouplingDesc) -> Result<CouplingId, JointError> {
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        self.couple(desc).map(CouplingId)
    }

    /// Stops two bodies touching, for a contact that another model carries: a pair of gears whose teeth are a
    /// coupling, not colliding shapes. Of two that are kept apart already it changes nothing.
    pub fn ignore_contacts(&mut self, a: BodyId, b: BodyId) {
        let ai = self.at(a);
        let bi = self.at(b);
        let pair = (ai.min(bi), ai.max(bi));
        if let Err(at) = self.ignored.binary_search(&pair) {
            self.ignored.insert(at, pair);
            self.drop_contacts(|a, b| (a, b) != pair);
            self.edits += 1;
        }
    }

    /// Lets two bodies touch again that [`World::ignore_contacts`] kept apart; what they touch with is found at the next
    /// search.
    pub fn allow_contacts(&mut self, a: BodyId, b: BodyId) {
        let (ai, bi) = (self.at(a), self.at(b));
        if let Ok(at) = self.ignored.binary_search(&(ai.min(bi), ai.max(bi))) {
            self.ignored.remove(at);
            self.edits += 1;
            // They may stand in each other as they sleep.
            self.wake_tree_of(ai);
            self.wake_tree_of(bi);
        }
    }

    /// Puts a body in a collision group: bodies in the same group (other than 0, no group) never touch each other.
    /// A machine's parts that slide inside one another (a telescopic boom's nested sections, a cylinder's rod in
    /// its barrel) are one group, as their shapes are solid where the real parts are hollow.
    pub fn set_group(&mut self, body: BodyId, group: u32) {
        let bi = self.at(body);
        if bi >= self.bodies.len() {
            return;
        }
        if self.groups.len() <= bi {
            self.groups.resize(bi + 1, 0);
        }
        let was = self.groups.get_mut(bi).map_or(group, |g| core::mem::replace(g, group));
        self.edits += 1;
        if group != was {
            // It may touch what it did not, or no longer what it rested on.
            self.wake_tree_of(bi);
            // Which bodies the broad phase looks at together goes by their groups.
            self.moves += 1;
        }
        if group != 0 {
            let groups = core::mem::take(&mut self.groups);
            let same = |a: usize, b: usize| groups.get(a).zip(groups.get(b)).is_some_and(|(x, y)| x == y);
            self.drop_contacts(|a, b| !same(a, b) || !(a == bi || b == bi));
            self.groups = groups;
        }
    }

    /// Sets a one-axis joint's drive as a straight line in its rate, held until changed: a torque
    /// `τ = torque − damping · ω` on a hinge, or a force `F = force − damping · v` on a slider. The damping is solved
    /// implicitly in every substep, so a stiff drive (an electric motor's `k²/R`, a hydraulic cylinder's `A²/G`)
    /// stays stable at any value (`docs/decisions.md`, entry 4). A drive of the wrong kind for the joint is ignored. A
    /// new drive wakes the joint's tree; the same drive set again changes nothing, and wakes nothing.
    pub fn set_joint_drive(&mut self, joint: JointId, drive: Drive) {
        let ji = self.joint_at(joint);
        self.free_for_drive(ji, drive);
        // A hinge that closes a loop has a rate to drive once it is in the tree (`closing.rs`).
        let still =
            matches!(drive, Drive::Torque { torque, damping } if torque.value() == 0.0 && damping.value() == 0.0);
        if self.is_loop(joint) && !still && !self.seat(ji) {
            self.refused += 1;
            return;
        }
        let locked = self.locks.get(&ji).map(super::lock::Lock::kind);
        let Some(j) = self.joints.get_mut(ji) else { return };
        let Some((was, finite)) = lay_drive(j, locked.unwrap_or(j.desc.kind), drive) else { return };
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        if Roster::other_drive(was, (j.drive, j.drive_damping)) {
            self.lone.roster.other();
        }
        if !finite {
            self.refused += 1;
        }
        self.wake_joint(ji);
    }

    /// Applies a force (world, in newtons) at a world point for the next step only, and wakes the body. A force or
    /// point that is not finite is not applied, and is counted ([`World::refused`]).
    pub fn apply_force(&mut self, body: BodyId, force: DVec3, point: DVec3) {
        let bi = self.at(body);
        if !(force.is_finite() && point.is_finite()) {
            self.refused += 1;
            return;
        }
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        if let Some(tree) = self.load_link(bi, self.kept_force(force), point) {
            // Kept for the contacts' path check and reach, which count what it can do over the coming step (round 14
            // review, finding 1: a leader pushed back within a step was passed by its follower, the search taking it
            // at the speed it had; `World::push_on`).
            self.pushes.push((bi, point, force));
            if let Some(t) = self.trees.get_mut(tree) {
                t.asleep = false;
                t.still_time = 0.0;
                t.poked = true;
            }
        }
    }

    /// Adds a force (world) at a world point to body `body`'s link for the coming step, as it moves through the free
    /// motion, waking nothing; its tree, if it is a link's.
    pub(super) fn load_link(&mut self, body: usize, force: DVec3, point: DVec3) -> Option<usize> {
        let b = self.bodies.get(body)?;
        let Place::Link { tree, link } = b.place else { return None };
        let l = self.trees.get_mut(tree)?.links.get_mut(link)?;
        match b.rider.and_then(|rides| Some((l.pose.compose(&rides.offset).position, l.riders.get_mut(rides.index)?))) {
            // A rider's own, held at its centre of mass through the free motion (`Rider::torque`).
            Some((centre, r)) => {
                r.force += force;
                r.torque += (point - centre).cross(force);
            }
            None => {
                l.force += force;
                l.torque += (point - l.pose.position).cross(force);
            }
        }
        Some(tree)
    }

    /// What the next step weighs, for the threads it runs on (`pool.rs`).
    pub(super) fn load(&self) -> super::pool::Load {
        let added = self.trees.iter().skip(self.trees_counted).map(|t| t.links.len()).sum::<usize>();
        super::pool::Load { awake: self.awake_links + added, trees: self.trees.len(), apart: self.lone.work_apart() }
    }

    /// Advances the world by one step.
    pub fn step(&mut self) {
        super::pool::run(self.load(), || self.step_once());
    }

    /// Runs `work` on the threads the world's next step would run on (`pool.rs`), and returns what it returns: for a
    /// host to check the pool its steps take is the thread plan's (`kn-loadbench`).
    pub fn on_step_pool<R: Send>(&self, work: impl FnOnce() -> R + Send) -> R {
        super::pool::run(self.load(), work)
    }

    /// A body's pose, or `None` if it does not exist.
    #[must_use]
    pub fn pose(&self, body: BodyId) -> Option<Pose> {
        let bi = self.at(body);
        match self.bodies.get(bi)?.place {
            Place::Static(s) => self.statics.get(s).copied(),
            Place::Link { .. } => Some(self.pose_of(bi)),
            Place::Removed => None,
        }
    }

    /// What a dynamic body weighs as it moves, with whatever is welded rigidly to it, or `None` for a static body or
    /// one that does not exist.
    #[must_use]
    pub fn moving_mass(&self, body: BodyId) -> Option<kn_units::Kilograms> {
        let Place::Link { tree, link } = self.bodies.get(self.at(body))?.place else { return None };
        self.trees.get(tree)?.links.get(link).map(|l| kn_units::Kilograms::new(l.mass))
    }

    /// A body's linear and angular velocity (world), or `None` if it does not exist. A static body's is zero.
    #[must_use]
    pub fn velocity(&self, body: BodyId) -> Option<(DVec3, DVec3)> {
        let bi = self.at(body);
        match self.bodies.get(bi)?.place {
            Place::Static(_) => Some((DVec3::ZERO, DVec3::ZERO)),
            Place::Link { tree, link } => {
                let t = self.trees.get(tree)?;
                let l = t.links.get(link)?;
                Some((t.point_velocity(link, self.pose_of(bi).position), l.v.ang))
            }
            Place::Removed => None,
        }
    }

    /// A body's shape.
    #[must_use]
    pub fn shape(&self, body: BodyId) -> Option<Shape> {
        let bi = self.at(body);
        self.bodies.get(bi).map(|b| b.shape)
    }

    /// A body's material.
    #[must_use]
    pub fn material(&self, body: BodyId) -> Option<Material> {
        let bi = self.at(body);
        self.bodies.get(bi).map(|b| b.material)
    }

    /// Wakes a body's tree and keeps it awake through the next sleep update, as a force on it would: what a caller
    /// that holds something awake on purpose calls each step (a running engine's shake on its frame, a measurement of a
    /// settled load). Setting a drive or a row again unchanged no longer does this: it changes nothing.
    pub fn wake(&mut self, body: BodyId) {
        let bi = self.at(body);
        let Some(tree) = self.tree_of(bi) else { return };
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        if let Some(t) = self.trees.get_mut(tree) {
            t.asleep = false;
            t.still_time = 0.0;
            t.poked = true;
        }
    }

    /// Whether a body is asleep (resting, not simulated until something touches it).
    #[must_use]
    pub fn is_asleep(&self, body: BodyId) -> bool {
        let bi = self.at(body);
        match self.bodies.get(bi).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => self.trees.get(tree).is_some_and(|t| t.asleep),
            _ => false,
        }
    }

    /// The bodies, in the order they were added but for those in a removed body's place (removed ones and the ropes'
    /// mass nodes left out).
    pub fn bodies(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.bodies
            .iter()
            .enumerate()
            .filter(|&(i, b)| b.place != Place::Removed && !self.rope_nodes.has(i))
            .map(|(i, _)| self.body_id(i))
    }

    /// A joint's load in its child-side frame at the anchor (see [`World::joint_frame`]), from the last step.
    #[must_use]
    pub fn joint_load(&self, joint: JointId) -> Option<JointLoad> {
        let ji = self.joint_at(joint);
        self.joints.get(ji).map(|j| j.load)
    }

    /// The frame a joint's load is given in, in the world: the child side's joint frame at its anchor. When a
    /// joint was made with a static body as its child, the sides are swapped and the moving body is the child.
    #[must_use]
    pub fn joint_frame(&self, joint: JointId) -> Option<Pose> {
        let ji = self.joint_at(joint);
        let j = self.joints.get(ji)?;
        Some(self.pose_of(j.child).compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child)))
    }

    /// A joint's member stresses from the last step, if it holds a member.
    #[must_use]
    pub fn joint_stress(&self, joint: JointId) -> Option<Stress> {
        let ji = self.joint_at(joint);
        self.joints.get(ji).and_then(|j| j.stress)
    }

    /// Whether a joint closes a loop (it is held by constraint rows, not a tree's coordinates).
    #[must_use]
    pub fn is_loop(&self, joint: JointId) -> bool {
        let ji = self.joint_at(joint);
        self.joints.get(ji).is_some_and(|j| j.place == JointPlace::Loop)
    }

    /// The widest a loop joint stands open now, and which: the distance between its two anchors, the farthest over
    /// the loop joints (`None` with none). A loop's rows hold it shut to the projection's tolerance; the stress gate
    /// reports it.
    #[must_use]
    pub fn worst_loop_gap(&self) -> Option<(JointId, Meters)> {
        self.joints
            .iter()
            .enumerate()
            .filter(|(_, j)| j.place == JointPlace::Loop)
            .map(|(i, j)| {
                let a = self.pose_of(j.parent).transform_point(j.desc.anchor_parent);
                let b = self.pose_of(j.child).transform_point(j.desc.anchor_child);
                let play = j.desc.kind.clearance().map_or(0.0, Meters::value);
                (self.joint_id(i), kn_math::det::max((b - a).length() - play, 0.0))
            })
            .fold(None, |worst: Option<(JointId, f64)>, (j, gap)| match worst {
                Some((_, w)) if w >= gap => worst,
                _ => Some((j, gap)),
            })
            .map(|(j, gap)| (j, Meters::new(gap)))
    }

    /// A joint's two bodies, parent and child.
    #[must_use]
    pub fn joint_bodies(&self, joint: JointId) -> Option<(BodyId, BodyId)> {
        let ji = self.joint_at(joint);
        self.joints.get(ji).map(|j| (self.body_id(j.parent), self.body_id(j.child)))
    }

    /// The unbroken joints, in the order they were made.
    pub fn joints(&self) -> impl Iterator<Item = JointId> + '_ {
        self.joints.iter().enumerate().filter(|(_, j)| j.place != JointPlace::Broken).map(|(i, _)| self.joint_id(i))
    }

    /// Joints made, broken ones included.
    #[must_use]
    pub fn joint_count(&self) -> usize {
        self.joints.len()
    }

    /// Whether a joint has broken, by itself or with a body it was on.
    #[must_use]
    pub fn is_broken(&self, joint: JointId) -> bool {
        let ji = self.joint_at(joint);
        self.joints.get(ji).map_or(joint.0 < self.joints.len(), |j| j.place == JointPlace::Broken)
    }

    /// A hinge's angle and rate or a slider's travel and rate, if the joint is a tree joint; a loose pin's angle within
    /// half a turn either way.
    #[must_use]
    pub fn joint_motion(&self, joint: JointId) -> Option<JointMotion> {
        let ji = self.joint_at(joint);
        let (q, rate) = match (self.locks.get(&ji), self.joints.get(ji)?.place) {
            (Some(lock), _) => (lock.position(), 0.0),
            (None, JointPlace::Tree { tree, link }) => {
                let l = self.trees.get(tree)?.links.get(link)?;
                (l.q, l.qd.x)
            }
            _ => return self.pin_motion(ji),
        };
        match q {
            JointPos::Angle(a) => {
                Some(JointMotion::Turning { angle: Radians::new(a), rate: RadiansPerSecond::new(rate) })
            }
            JointPos::Travel(d) => {
                Some(JointMotion::Sliding { travel: Meters::new(d), rate: MetersPerSecond::new(rate) })
            }
            _ => None,
        }
    }

    /// How fast a joint inside a tree moves, in rad/s or m/s: a ball's turning too; `None` for one closing a loop, broken,
    /// a weld or a bushing. Locked, none.
    #[must_use]
    pub fn joint_speed(&self, joint: JointId) -> Option<f64> {
        let ji = self.joint_at(joint);
        if self.locks.contains_key(&ji) {
            return Some(0.0);
        }
        let JointPlace::Tree { tree, link } = self.joints.get(ji)?.place else { return None };
        let l = self.trees.get(tree)?.links.get(link)?;
        matches!(l.q, JointPos::Angle(_) | JointPos::Travel(_) | JointPos::Rot(_)).then(|| l.qd.length())
    }

    /// The effort a coupling put on one of its joints over the last step (a gear mesh's torque on its shaft),
    /// or `None` if the joint is not one of its terms.
    #[must_use]
    pub fn coupling_effort(&self, coupling: CouplingId, joint: JointId) -> Option<Effort> {
        let ji = self.joint_at(joint);
        let c = self.couplings.get(coupling.0)?;
        let &(_, ratio) = c.terms.iter().find(|&&(j, _)| j == ji)?;
        let value = ratio * c.load;
        Some(match self.joints.get(ji)?.desc.kind {
            crate::JointKind::Slider { .. } => Effort::Force(Newtons::new(value)),
            _ => Effort::Torque(NewtonMeters::new(value)),
        })
    }

    /// The total kinetic energy of the awake bodies.
    #[must_use]
    pub fn kinetic_energy(&self) -> Joules {
        Joules::new(self.trees.iter().filter(|t| !t.asleep).map(Tree::kinetic_energy).sum())
    }

    /// Steps taken since the world was made.
    #[must_use]
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// How many times a tree's motion could not be integrated (its inertia singular, or its state no longer finite):
    /// the tree was stopped where its substep started and put to sleep. Zero in a sound world; the stress gate's
    /// scenes and fuzzer count it as a failure.
    #[must_use]
    pub fn faults(&self) -> u64 {
        self.faults
    }

    /// How many times the packed solver left a contact constraint unsettled: its velocity residual still above
    /// `kn-constraint`'s tolerance after a pass's last sweep. Each is a solve that did not converge, kept as it stood;
    /// counted, never hidden (the round 14 review, finding 5). The stress gate reports it.
    #[must_use]
    pub fn unsettled(&self) -> u64 {
        self.unsettled
    }

    /// Inputs refused for not being finite since the world was made: a drive, which lets its joint go, or a force,
    /// which is not applied. A refusal is the caller's fault, not the solver's, so it is not among
    /// [`World::faults`]; but it is never silent.
    #[must_use]
    pub fn refused(&self) -> u64 {
        self.refused
    }

    /// The substeps the last step took: the settings' count, or more while something turned fast.
    #[must_use]
    pub fn substeps_last(&self) -> usize {
        self.substeps_now
    }

    /// Bodies, awake bodies and contact points, for the performance overlay.
    #[must_use]
    pub fn counts(&self) -> (usize, usize, usize) {
        let awake = self.trees.iter().filter(|t| !t.asleep).map(|t| t.links.len()).sum();
        let contacts = self.contacts.point_count();
        (self.bodies().count(), awake, contacts)
    }
}

/// Gives joint `j`, which moves as `kind`, the drive `drive`: the effort and damping it had, and whether the new ones are finite. None
/// where that is no change, or the drive is not for such a joint.
pub(super) fn lay_drive(j: &mut JointEntry, kind: crate::JointKind, drive: Drive) -> Option<((f64, f64), bool)> {
    let (effort, damping) = match (drive, kind) {
        (Drive::Torque { torque, damping }, crate::JointKind::Hinge { .. }) => (torque.value(), damping.value()),
        (Drive::Force { force, damping }, crate::JointKind::Slider { .. }) => (force.value(), damping.value()),
        _ => return None,
    };
    // A drive that is not finite is not applied (a NaN damping once became none; the safety audit, N2), and it
    // lets the joint go, counted (`World::refused`): kept, the last finite drive went on acting while a network
    // whose line had turned NaN set it again every step (the round 10a review, finding 3).
    let finite = effort.is_finite() && damping.is_finite();
    // A drive set again unchanged is no change: it does not wake the tree, so a tree held still by a steady drive
    // may sleep (`tyres-tracks-rail.md` §4.2, step 6).
    if finite
        && j.drive.to_bits() == effort.to_bits()
        && j.drive_damping.to_bits() == kn_math::det::max(damping, 0.0).to_bits()
    {
        return None;
    }
    let was = (j.drive, j.drive_damping);
    j.drive = if finite { effort } else { 0.0 };
    j.drive_damping = if finite { kn_math::det::max(damping, 0.0) } else { 0.0 };
    Some((was, finite))
}
