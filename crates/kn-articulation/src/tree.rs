//! A tree of links: its links, their joints and articulated-body quantities, and its free root.

use kn_math::{DMat3, DQuat, DVec3};

use kn_body::{Pose, Si, Sv};

use crate::JointDesc;

/// What a link hangs from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Parent {
    /// Nothing: the tree's free-floating root.
    Free,
    /// A static body (by its index among the statics): the root of a tree fixed to the world.
    World(usize),
    /// Another link of the same tree, by its index (always lower than this link's).
    Link(usize),
}

/// A joint's position.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum JointPos {
    /// No joint coordinate (fixed joint, or a free root).
    None,
    /// A hinge's angle, in radians.
    Angle(f64),
    /// A slider's travel, in metres.
    Travel(f64),
    /// A ball joint's rotation of the child frame relative to the parent frame.
    Rot(DQuat),
    /// A bushing's travel of its child frame from the parent frame (in the parent frame's axes) and its rotation
    /// relative to it: a slide then a ball (`slide.rs`).
    Bushing {
        /// The travel, in metres.
        travel: DVec3,
        /// The rotation.
        rot: DQuat,
    },
}

impl JointPos {
    /// Whether its rate is a relative angular velocity in world axes, its position a rotation (a ball's, a
    /// bushing's).
    #[must_use]
    pub fn turns_freely(&self) -> bool {
        matches!(self, Self::Rot(_) | Self::Bushing { .. })
    }
}

/// One link: a body in a tree, with its joint to its parent.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Link {
    /// The body's index in the world.
    pub body: usize,
    /// What it hangs from.
    pub parent: Parent,
    /// The joint to the parent (`None` for a free root), its index in the world, and its description.
    pub joint: Option<(usize, JointDesc)>,
    /// Its joint's position.
    pub q: JointPos,
    /// Joint velocity: rad/s or m/s per degree of freedom (a ball's is the relative angular velocity, world axes).
    pub qd: DVec3,
    /// The body's pose.
    pub pose: Pose,
    /// The body's mass.
    pub mass: f64,
    /// Principal central inertia in the body's axes.
    pub inertia: DVec3,
    /// Inertia that moves with it but is not its mass (a fluid's added mass and inertia), about its centre of mass in
    /// its own axes; zero for none. Never in [`Link::mass`], so gravity does not weigh it (`consistency.md` §2).
    pub added: Si,
    /// Its linear damping `C`, about its centre of mass in its own axes (symmetric, positive semidefinite; zero for
    /// none): the wrench `−C v` on its motion `v`, taken implicitly in the free motion (`dynamics.rs`, `velocity`).
    pub damping: Si,
    /// External force (world, through the centre of mass) and moment, applied for one step.
    pub force: DVec3,
    /// External moment (world), applied for one step.
    pub torque: DVec3,
    /// Spatial velocity about the link's reference point `dyn_.at`.
    pub v: Sv,
    /// Its articulated-body quantities for the current substep.
    pub dyn_: LinkDynamics,
    /// Its Runge-Kutta bookkeeping for the current substep.
    pub rk: Stage,
    /// The bodies welded into it, when it is a composite of several (`composite.rs`): then its pose, mass and inertia
    /// are theirs combined, its pose at their centre of mass along their principal axes, and `body` is the first
    /// rider's. Empty for a link that is one body.
    pub riders: Vec<crate::Rider>,
    /// A bushing's slide, the first of its joint's two parts (`slide.rs`); `None` for every other joint.
    pub slide: Option<Box<crate::Slide>>,
}

/// A link's Runge-Kutta bookkeeping for one substep.
#[derive(Clone, Copy, Default, serde::Serialize, serde::Deserialize)]
pub struct Stage {
    /// The joint position at the substep's start.
    pub start: Option<JointPos>,
    /// The joint position and rate at the current Runge-Kutta step's start.
    pub q0: Option<JointPos>,
    /// The joint rate at the current Runge-Kutta step's start.
    pub qd0: DVec3,
    /// The weighted sums of the stages' rates and accelerations.
    pub sum_qd: DVec3,
    /// The weighted sum of the stages' accelerations.
    pub sum_qdd: DVec3,
    /// The rate the free motion ended with.
    pub qd_free: DVec3,
    /// The link's spatial velocity, about its centre of mass, at the current Runge-Kutta step's start, read by its
    /// damping ([`Link::damping`]); set by the step's first stage.
    pub v_damp: Option<Sv>,
    /// The link's spatial velocity at the substep's start, about its reference point then: with the free motion's end
    /// velocity it gives a round contact's slip over the free motion (`kn-constraint`, `rows.rs`).
    pub v_start: Sv,
    /// The reference point `v_start` is about.
    pub start_at: DVec3,
    /// The link's pose at the substep's start: with its pose at the free motion's end it gives how far a point of the
    /// link moved through the free motion (`kn-constraint`, `Scene::free_motion`). Left out of the state's printout,
    /// which the substep's start already gives (`start`).
    #[serde(default)]
    pub pose_start: Pose,
    /// The joint's rate at the substep's start, beside `pose_start`: with the free motion's end rate and its travel it
    /// gives how far that travel curved from the trapezoid's (`kn-constraint`, `Scene::free_motion`). Left out of the
    /// state's printout as `pose_start` is.
    #[serde(default)]
    pub qd_start: DVec3,
    /// The link's rotation at the free motion's end, where the constraint solver leaves its velocity (for
    /// [`Tree::keep_momenta`]).
    pub rot_free: DQuat,
    /// The link's angular velocity at the free motion's end, before the constraint solve (for
    /// [`Tree::keep_momenta`]).
    pub w_free: DVec3,
    /// The link's rotation once moved on by the solve's change in velocity, before any position projection.
    pub rot_moved: DQuat,
    /// Its joint coordinate moves over the substep by its end rate, `q = q_start + h q̇`, without the free motion's
    /// curvature (`½ h² q̈` and higher): its free motion ends at `q_start + h q̇_free` (`Tree::integrate_free`), and the
    /// solve's change in its rate moves it on from there; a free root's link, its pose likewise. Set for one substep by
    /// the constraint solver, before the free motion, on a tree a stiff drive or a compliant coupling's rows act on
    /// (`kn-constraint`, `substep.rs`); cleared by the free motion.
    pub by_end_rate: bool,
}

impl core::fmt::Debug for Stage {
    // As derived, but `by_end_rate` only where set: a world's state written for its hash (`kn-physics`,
    // `World::write_state`) is unchanged where no joint moves by its end rate (the free motion clears it).
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut d = f.debug_struct("Stage");
        d.field("start", &self.start)
            .field("q0", &self.q0)
            .field("qd0", &self.qd0)
            .field("sum_qd", &self.sum_qd)
            .field("sum_qdd", &self.sum_qdd)
            .field("qd_free", &self.qd_free)
            .field("v_damp", &self.v_damp)
            .field("v_start", &self.v_start)
            .field("start_at", &self.start_at)
            .field("rot_free", &self.rot_free)
            .field("w_free", &self.w_free)
            .field("rot_moved", &self.rot_moved);
        if self.by_end_rate {
            d.field("by_end_rate", &self.by_end_rate);
        }
        d.finish()
    }
}

/// A link's articulated-body quantities for the current substep (RBDA table 7.1).
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct LinkDynamics {
    /// The link's reference point (its centre of mass when last computed), about which its spatial quantities are.
    pub at: DVec3,
    /// The joint's degrees of freedom.
    pub n: usize,
    /// The joint's motion subspace, one column a degree of freedom (`S`).
    pub s: [Sv; 3],
    /// The velocity-product acceleration (`c`).
    pub c: Sv,
    /// The articulated-body inertia (`Iᴬ`).
    pub ia: Si,
    /// The articulated bias force (`pᴬ`).
    pub pa: Sv,
    /// The bias force from pass 1, before the children's are added (for the readout).
    pub pa1: Sv,
    /// The link's spatial velocity that bias force was found at (for a composite's riders' readout).
    pub vb: Sv,
    /// `U = Iᴬ S`.
    pub u: [Sv; 3],
    /// `D⁻¹ = (Sᵀ U)⁻¹`, with the armature added.
    pub dinv: DMat3,
    /// The generalized joint force (`τ`).
    pub tau: DVec3,
    /// The implicit spring-damper term added to `D` (`h c + h² k`).
    pub armature: f64,
    /// A motor's generalized force on the joint (first coordinate).
    pub drive: f64,
    /// The drive's fall in force per unit of joint rate, solved implicitly (`docs/decisions.md`, entry 4).
    pub drive_damping: f64,
    /// The armature for the joint's geometric stiffness (`stiff.rs`): constant for the tree, added whenever a step
    /// is taken.
    pub geometric: f64,
    /// Whether the joint has been given its armature before: one raised later catches its joint's motion (`stiff.rs`).
    pub armed: bool,
    /// How much of it came up since the last free motion, and does not turn with the joint yet.
    pub still: f64,
    /// The geometric stiffness the loop joints' design forces may give the joint before its armature is raised, in
    /// N·m/rad: raised to twice their stiffness when they pass it, never lowered (`stiff.rs`).
    pub loop_design: f64,
    /// `u = τ − Sᵀ pᴬ`.
    pub uu: DVec3,
    /// Whether the joint is held still by its stop at this stage of the free motion (`lean.rs`): false outside it.
    #[serde(skip)]
    pub locked: bool,
    /// What a ball's conditioning floor (`BALL_CONDITION`) last came to, kg·m²: kept through a free motion in which joints
    /// lean on their stops (`lean.rs`).
    #[serde(skip)]
    pub ball_floor: f64,
    /// The link's spatial acceleration.
    pub a: Sv,
    /// The joint's acceleration.
    pub qdd: DVec3,
    /// Constraint impulses applied this substep, for the joint-load readout.
    pub impulse: Sv,
    /// Constraint impulses on the joint's coordinates this substep, for the readout.
    pub joint_impulse: DVec3,
    /// The ratio couplings' share of `joint_impulse`: a gear mesh's torque acts on the gear, not through its
    /// bearing, so the joint-load readout leaves it out.
    pub mesh_impulse: DVec3,
    /// Scratch for impulse propagation.
    pub sp: Sv,
    /// Scratch for impulse propagation: the joint-space part.
    pub su: DVec3,
    /// Whether the scratch holds a propagated impulse to clear.
    pub dirty: bool,
    /// Scratch: the link's velocity change from a propagated impulse (and the readout's transmitted force).
    pub dv: Sv,
    /// Scratch: the joint's rate change from a propagated impulse.
    pub dqd: DVec3,
    /// The joint-space articulated impulse of the impulses pushed and not yet flushed (`sparse.rs`).
    pub pending_u: DVec3,
    /// Scratch: marks a link already on a span being gathered (`sparse.rs`); clear between uses.
    pub mark: bool,
    /// Its operational-space inverse inertia `Ω`, as six columns: its velocity change per unit spatial impulse at
    /// its reference point, each column the answer to one unit of torque (x, y, z) then of force (`omega.rs`).
    pub omega: [Sv; 6],
}

impl Default for LinkDynamics {
    fn default() -> Self {
        Self {
            at: DVec3::ZERO,
            n: 0,
            s: [Sv::ZERO; 3],
            c: Sv::ZERO,
            ia: Si::ZERO,
            pa: Sv::ZERO,
            pa1: Sv::ZERO,
            vb: Sv::ZERO,
            u: [Sv::ZERO; 3],
            dinv: DMat3::IDENTITY,
            tau: DVec3::ZERO,
            armature: 0.0,
            drive: 0.0,
            drive_damping: 0.0,
            geometric: 0.0,
            armed: false,
            still: 0.0,
            loop_design: 0.0,
            uu: DVec3::ZERO,
            locked: false,
            ball_floor: 0.0,
            a: Sv::ZERO,
            qdd: DVec3::ZERO,
            impulse: Sv::ZERO,
            joint_impulse: DVec3::ZERO,
            mesh_impulse: DVec3::ZERO,
            sp: Sv::ZERO,
            su: DVec3::ZERO,
            dirty: false,
            dv: Sv::ZERO,
            dqd: DVec3::ZERO,
            pending_u: DVec3::ZERO,
            mark: false,
            omega: [Sv::ZERO; 6],
        }
    }
}

/// A tree of links.
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct Tree {
    /// Links in topological order: every parent before its children. Empty when the tree has been dissolved.
    pub links: Vec<Link>,
    /// A free root's angular velocity and centre-of-mass velocity (world).
    pub root_w: DVec3,
    /// A free root's centre-of-mass velocity (world).
    pub root_v: DVec3,
    /// The free root's spatial velocity about its centre of mass, and its articulated inertia's inverse.
    pub root_sv: Sv,
    /// The free root's articulated inertia's inverse.
    pub root_ia_inv: Si,
    /// Whether it is asleep: still, and skipped by the solver.
    pub asleep: bool,
    /// How long it has been still, in seconds.
    pub still_time: f64,
    /// Each link's pose at the start of its sleep window (`rest.rs`, [`crate::excursion`]); empty, or of another
    /// length than `links`, when the window must start again.
    pub rest: Vec<Pose>,
    /// Woken this step by a touch, which wakes it alone (`kn-physics`, `world/sleep.rs`).
    pub touched: bool,
    /// How long its sleep window has run, s.
    pub rest_age: f64,
    /// Whether something outside the solver acted on it since the last sleep update (a force, a mass, a joint, a rope,
    /// a teleport, a split): it is then held awake with its neighbours (`kn-physics`, `world/sleep.rs`).
    pub poked: bool,
    /// The free root's Runge-Kutta bookkeeping for the current substep.
    pub root_rk: RootStage,
    /// Loop joints' and contacts' forces on its links held through the current substep's free motion, by link.
    pub held: Vec<Held>,
    /// The free root's articulated impulse of the impulses pushed and not yet flushed (`sparse.rs`).
    pub pending_root: Sv,
    /// Whether impulses are pushed and not yet flushed.
    pub pending: bool,
    /// Scratch for a path through the tree.
    pub path: Vec<usize>,
    /// Whether the packed solver steps this single free link whole, as one rigid body, though it carries riders (a
    /// composite): its response is then its inverse inertia, as a lone body's ([`Tree::is_lone`]), its articulated
    /// quantities unset. Set each step by the packed solver's plan (`kn-constraint`, `plan_lone`).
    pub rigid: bool,
    /// Links whose pose lags their joint positions after [`Tree::displace_joints`] (empty when none does): a
    /// projection moves the joints block by block, and each block reads only its own rows' links.
    pub stale: Vec<bool>,
    /// Whether nothing outside it acts on it this substep but uniform gravity, so that it keeps its momentum about
    /// its centre of mass exactly (`closed.rs`): marked by the constraint solver each substep before the momenta's
    /// move (`kn-constraint`, `closed.rs`). Not saved: it is marked again.
    #[serde(skip)]
    pub closed: bool,
    /// A free tree's totals at the current substep's start (`closed.rs`), until a closed tree's momenta's move takes
    /// them; `None` for a tree that is not free. Not saved: they are kept again at the next substep's start.
    #[serde(skip)]
    pub start: Option<crate::Totals>,
    /// The joint stops leaned on through the current free motion (`lean.rs`), empty outside it.
    #[serde(skip)]
    pub leaning: crate::lean::Leaning,
    /// It laid out for its free motion (`flat.rs`), kept for its answers and its momenta's move until the substep's end. Not saved, and left
    /// out of its printout: all of it is found again from the rest.
    #[serde(skip)]
    pub flat: crate::flat::Laid,
}

impl core::fmt::Debug for Tree {
    // As derived, but `flat`.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Tree")
            .field("links", &self.links)
            .field("root_w", &self.root_w)
            .field("root_v", &self.root_v)
            .field("root_sv", &self.root_sv)
            .field("root_ia_inv", &self.root_ia_inv)
            .field("asleep", &self.asleep)
            .field("still_time", &self.still_time)
            .field("rest", &self.rest)
            .field("touched", &self.touched)
            .field("rest_age", &self.rest_age)
            .field("poked", &self.poked)
            .field("root_rk", &self.root_rk)
            .field("held", &self.held)
            .field("pending_root", &self.pending_root)
            .field("pending", &self.pending)
            .field("path", &self.path)
            .field("rigid", &self.rigid)
            .field("stale", &self.stale)
            .field("closed", &self.closed)
            .field("start", &self.start)
            .field("leaning", &self.leaning)
            .finish()
    }
}

/// A force on a link held through a substep's free motion (see `held.rs` in `kn-constraint`): a loop joint's at a
/// point fixed in the link, so its moment turns with the link as a pin's does; a contact's through the link's centre
/// of mass with its moment fixed in the world; a joint stop's or a gear mesh's on the link's joint coordinates.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Held {
    /// The link.
    pub link: usize,
    /// The point it acts at, in the link's body frame.
    pub local: DVec3,
    /// The force (world).
    pub force: DVec3,
    /// A moment (world) added to the force's own.
    pub moment: DVec3,
    /// A generalized force on the link's joint, in its rates' axes.
    pub tau: DVec3,
    /// The joint whose loop or stop it is, by its index in the world, if it is one's.
    pub joint: Option<usize>,
    /// Whether it is a joint stop's: the tree finds in its place, through the free motion, what the joint leans on the stop
    /// with (`lean.rs`).
    pub stop: bool,
    /// The coupling or the external row whose it is, if it is a rigid one's.
    #[serde(default)]
    pub row: Option<HeldRow>,
}

/// A row across joints' coordinates whose force is held ([`Held::row`]), by its index in the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
pub enum HeldRow {
    /// A ratio coupling.
    Coupling(usize),
    /// An external row that binds, or whose spring is too stiff for the substep to follow.
    External(usize),
    /// A spring's external row soft enough for the substep to follow, by index.
    Spring(usize),
}

/// The free root's Runge-Kutta bookkeeping for one substep (centre-of-mass position and velocity, rotation and
/// angular velocity).
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct RootStage {
    /// The pose at the substep's start.
    pub start: Pose,
    /// The pose at the current Runge-Kutta step's start.
    pub pose0: Pose,
    /// The angular velocity at the current Runge-Kutta step's start.
    pub w0: DVec3,
    /// The centre-of-mass velocity at the current Runge-Kutta step's start.
    pub v0: DVec3,
    /// The weighted sum of the stages' velocities.
    pub sum_v: DVec3,
    /// The weighted sum of the stages' angular velocities.
    pub sum_w: DVec3,
    /// The weighted sum of the stages' accelerations.
    pub sum_a: DVec3,
    /// The weighted sum of the stages' angular accelerations.
    pub sum_alpha: DVec3,
    /// The free motion's displacement over the substep.
    pub dx: DVec3,
    /// The free motion's turn over the substep (a rotation vector).
    pub dth: DVec3,
    /// The velocity the free motion ended with.
    pub v_free: DVec3,
    /// The angular velocity the free motion ended with.
    pub w_free: DVec3,
}

impl Link {
    /// Whether it has neither added inertia nor damping: a rigid body whose response is its inverse inertia alone,
    /// which the packed solver can take.
    #[must_use]
    pub fn is_plain(&self) -> bool {
        self.added.is_zero() && self.damping.is_zero()
    }

    /// Its spatial inertia about its centre of mass in world axes, its body turned to `rotation`: its own and its
    /// added inertia (`Link::added`).
    #[must_use]
    pub fn central_inertia(&self, rotation: DQuat) -> Si {
        self.inertia_in(rotation, self.added.is_zero())
    }

    /// [`Link::central_inertia`], told whether it has no added inertia (`plain`).
    pub(crate) fn inertia_in(&self, rotation: DQuat, plain: bool) -> Si {
        let mass = DMat3::from_diagonal(DVec3::splat(self.mass));
        // `Si::rigid` about its own centre.
        let own = Si { aa: world_inertia(rotation, self.inertia), al: kn_body::spatial::skew(DVec3::ZERO), ll: mass };
        if plain { own } else { own + self.added.rotated(DMat3::from_quat(rotation)) }
    }

    /// Whether it turns on a hinge whose axis runs through its centre of mass along one of its principal axes, its
    /// inertia the same about the other two, with nothing that reads its angle: no stops, no spring about a rest angle
    /// (a drive's effort and its damping by rate are allowed). A shaft, a rotor, a flywheel, a wheel. If nothing hangs
    /// from it, its angle is cyclic: it enters neither its own dynamics nor any other link's (its inertia is the same at
    /// every angle, its centre does not orbit the axis; Goldstein, *Classical Mechanics*, 3rd ed., section 5.6), so no
    /// step need be short for its angle. Its rate still couples to its carrier through the gyroscopic moment (see
    /// [`Link::wobble`]).
    #[must_use]
    pub fn spins_on_its_axis(&self) -> bool {
        let Some((_, d)) = self.joint else { return false };
        // A stop reads the angle; so does a spring about a rest angle (spike W, `wheelspin-RESULTS.md`).
        if !matches!(d.kind, crate::JointKind::Hinge { limits: None }) || d.compliance.angular_stiffness.value() != 0.0
        {
            return false;
        }
        let axis = d.frame_child * DVec3::X;
        let off_axis = (d.anchor_child - axis * d.anchor_child.dot(axis)).length();
        let size = kn_math::det::max(d.anchor_child.length(), 1.0);
        let i = self.inertia;
        let scale = kn_math::det::max(i.x, kn_math::det::max(i.y, i.z));
        let same = |a: f64, b: f64| (a - b).abs() <= 1e-9 * scale;
        let on = |c: f64| c.abs() >= 1.0 - 1e-9;
        off_axis <= 1e-9 * size
            && ((on(axis.x) && same(i.y, i.z)) || (on(axis.y) && same(i.x, i.z)) || (on(axis.z) && same(i.x, i.y)))
    }
}

impl Link {
    /// A spinning leaf's fastest wobble on its carrier, rad/s: the nutation rate `ν = I_s ω / (I_t + I_c / n)` of a
    /// rotor of spin inertia `I_s` and transverse `I_t` spinning at `ω` on a carrier whose least principal moment `I_c` is
    /// shared by its `n` children (the gyroscopic moment per unit of transverse rate is the spin's momentum `I_s ω`;
    /// Goldstein, *Classical Mechanics*, 3rd ed., section 5.7, the fast top). A carrier fixed to the world has no such
    /// mode. Its spin's angle is cyclic ([`Link::spins_on_its_axis`]) but this mode is not, and a step must resolve it.
    #[must_use]
    pub fn wobble(&self, spin: f64, carrier: Option<(&Self, usize)>) -> f64 {
        let Some((c, children)) = carrier else { return 0.0 };
        let Some((_, d)) = self.joint else { return 0.0 };
        let axis = d.frame_child * DVec3::X;
        let i = self.inertia;
        let along = axis.abs();
        // The spin moment is the principal moment along the axis, the transverse one either other (they are equal).
        let (spin_i, across) = if along.x >= along.y && along.x >= along.z {
            (i.x, i.y)
        } else if along.y >= along.z {
            (i.y, i.x)
        } else {
            (i.z, i.x)
        };
        let least = kn_math::det::min(c.inertia.x, kn_math::det::min(c.inertia.y, c.inertia.z));
        let resisting = across + least / f64::from(u32::try_from(children.max(1)).unwrap_or(u32::MAX));
        if resisting > 0.0 { spin_i * spin / resisting } else { f64::INFINITY }
    }
}

/// What a link is rigidly part of: only fixed joints between them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigidPart {
    /// The world: a fixed joint from it to the tree's root, and only fixed joints up from the link.
    World,
    /// The tree's link at the top of the link's rigid part: the first up its path joined to its parent by anything
    /// but a fixed joint, or a free root.
    Link(usize),
}

impl Tree {
    /// What `link` is rigidly part of (see [`RigidPart`]): a welded lattice's members are all one rigid part with the
    /// link they are welded to.
    #[must_use]
    pub fn rigid_part(&self, mut link: usize) -> RigidPart {
        for _ in 0..self.links.len() {
            let Some(l) = self.links.get(link) else { break };
            match (l.parent, l.joint) {
                (Parent::Link(p), Some((_, d))) if d.kind == crate::JointKind::Fixed => link = p,
                (Parent::World(_), Some((_, d))) if d.kind == crate::JointKind::Fixed => return RigidPart::World,
                _ => break,
            }
        }
        RigidPart::Link(link)
    }

    /// Whether `a` of this tree and `b` of `other` (tree `ta` and `tb`) are one rigid body: one rigid part of one
    /// tree, or each fixed rigidly to the world. A loop joint between them holds identically.
    #[must_use]
    pub fn rigidly_joined(&self, (ta, a): (usize, usize), other: &Self, (tb, b): (usize, usize)) -> bool {
        match (self.rigid_part(a), other.rigid_part(b)) {
            (RigidPart::World, RigidPart::World) => true,
            (RigidPart::Link(x), RigidPart::Link(y)) => ta == tb && x == y,
            _ => false,
        }
    }

    /// Each link, whether nothing hangs from it (no link has it as its parent).
    #[must_use]
    pub fn leaves(&self) -> Vec<bool> {
        let mut leaf = vec![true; self.links.len()];
        for l in &self.links {
            if let Parent::Link(p) = l.parent
                && let Some(slot) = leaf.get_mut(p)
            {
                *slot = false;
            }
        }
        leaf
    }

    /// The lowest link on both `a`'s and `b`'s paths to the root, if they share one.
    #[must_use]
    pub fn common_ancestor(&self, a: usize, b: usize) -> Option<usize> {
        let mut on_a = vec![false; self.links.len()];
        let mut at = a;
        for _ in 0..=self.links.len() {
            *on_a.get_mut(at)? = true;
            match self.links.get(at).map(|l| l.parent) {
                Some(Parent::Link(p)) => at = p,
                _ => break,
            }
        }
        let mut at = b;
        for _ in 0..=self.links.len() {
            if on_a.get(at).copied()? {
                return Some(at);
            }
            match self.links.get(at).map(|l| l.parent) {
                Some(Parent::Link(p)) => at = p,
                _ => return None,
            }
        }
        None
    }

    /// Whether link `a` is link `b` or on its path to the root.
    #[must_use]
    pub fn above(&self, a: usize, b: usize) -> bool {
        let mut at = b;
        for _ in 0..=self.links.len() {
            if at == a {
                return true;
            }
            match self.links.get(at).map(|l| l.parent) {
                Some(Parent::Link(p)) => at = p,
                _ => return false,
            }
        }
        false
    }

    /// A one-link tree for a lone body.
    pub fn single(body: usize, pose: Pose, mass: f64, inertia: DVec3, w: DVec3, v: DVec3) -> Self {
        let link = Link {
            body,
            parent: Parent::Free,
            joint: None,
            q: JointPos::None,
            qd: DVec3::ZERO,
            pose,
            mass,
            inertia,
            added: kn_body::Si::ZERO,
            damping: kn_body::Si::ZERO,
            force: DVec3::ZERO,
            torque: DVec3::ZERO,
            // Its velocities from the start, about its centre (`dyn_.at`), as a teleport sets them: zero here, a
            // body made moving read as still until its first step.
            v: Sv::new(w, v),
            dyn_: LinkDynamics { at: pose.position, ..LinkDynamics::default() },
            rk: Stage::default(),
            riders: Vec::new(),
            slide: None,
        };
        Self { links: vec![link], root_w: w, root_v: v, root_sv: Sv::new(w, v), ..Self::default() }
    }

    /// Whether the root floats free (no joint to the world).
    pub fn is_free(&self) -> bool {
        self.links.first().is_some_and(|l| l.parent == Parent::Free)
    }

    /// Whether any link hangs from a bushing (`slide.rs`).
    #[must_use]
    pub fn has_slides(&self) -> bool {
        self.links.iter().any(|l| l.slide.is_some())
    }

    /// The world velocity of a body point at `p` on link `i`, from the current substep's spatial velocities.
    pub fn point_velocity(&self, i: usize, p: DVec3) -> DVec3 {
        self.links.get(i).map_or(DVec3::ZERO, |l| l.v.point_velocity(p - l.dyn_.at))
    }

    /// Kinetic energy, for sleeping and for tests.
    pub fn kinetic_energy(&self) -> f64 {
        self.links
            .iter()
            .map(|l| {
                let d = l.pose.position - l.dyn_.at;
                let i = if l.added.is_zero() {
                    Si::rigid(l.mass, d, world_inertia(l.pose.rotation, l.inertia))
                } else {
                    l.central_inertia(l.pose.rotation).shift(d)
                };
                0.5 * l.v.dot(i.mul_motion(l.v))
            })
            .sum()
    }
}

/// A body's central inertia in world axes, `R diag(I) Rᵀ`.
pub fn world_inertia(rotation: DQuat, principal: DVec3) -> DMat3 {
    let r = DMat3::from_quat(rotation);
    DMat3::from_cols(r.x_axis * principal.x, r.y_axis * principal.y, r.z_axis * principal.z) * r.transpose()
}
