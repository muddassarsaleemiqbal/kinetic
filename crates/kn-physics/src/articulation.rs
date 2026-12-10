//! Articulations: trees of links joined by joints, in reduced (joint) coordinates.
//!
//! Every dynamic body belongs to exactly one tree. A lone body is a one-link tree with a free-floating root; a
//! body joined to the world or to another tree's link becomes a link of that tree. The forward dynamics is
//! Featherstone's articulated-body algorithm (*Rigid Body Dynamics Algorithms*, Springer 2008, table 7.1) in
//! absolute coordinates; the same algorithm's quantities give each joint's transmitted force (`f = Iᴬ a + pᴬ`,
//! RBDA section 7.3) and the tree's response to an impulse (Mirtich, *Impulse-based Dynamic
//! Simulation of Rigid Body Systems*, PhD thesis, UC Berkeley 1996, chapter 4).

mod dynamics;
mod kinematics;
mod response;
mod rigid;
mod rk4;

pub(crate) use dynamics::{u_mul, ut};
pub(crate) use response::Source;
pub(crate) use rigid::{Rigid, free_motion};

use kn_math::{DMat3, DQuat, DVec3};

use crate::joint::JointDesc;
use crate::pose::Pose;
use crate::spatial::{Si, Sv};

/// What a link hangs from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Parent {
    /// Nothing: the tree's free-floating root.
    Free,
    /// A static body (by its index among the statics): the root of a tree fixed to the world.
    World(usize),
    /// Another link of the same tree, by its index (always lower than this link's).
    Link(usize),
}

/// A joint's position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum JointPos {
    /// No joint coordinate (fixed joint, or a free root).
    None,
    /// A hinge's angle, in radians.
    Angle(f64),
    /// A slider's travel, in metres.
    Travel(f64),
    /// A ball joint's rotation of the child frame relative to the parent frame.
    Rot(DQuat),
}

/// One link: a body in a tree, with its joint to its parent.
#[derive(Clone, Debug)]
pub(crate) struct Link {
    /// The body's index in the world.
    pub(crate) body: usize,
    pub(crate) parent: Parent,
    /// The joint to the parent (`None` for a free root), its index in the world, and its description.
    pub(crate) joint: Option<(usize, JointDesc)>,
    pub(crate) q: JointPos,
    /// Joint velocity: rad/s or m/s per degree of freedom (a ball's is the relative angular velocity, world axes).
    pub(crate) qd: DVec3,
    pub(crate) pose: Pose,
    pub(crate) mass: f64,
    /// Principal central inertia in the body's axes.
    pub(crate) inertia: DVec3,
    /// External force (world, through the centre of mass) and moment, applied for one step.
    pub(crate) force: DVec3,
    pub(crate) torque: DVec3,
    /// Spatial velocity about the link's reference point `dyn_.at`.
    pub(crate) v: Sv,
    pub(crate) dyn_: LinkDynamics,
    pub(crate) rk: Stage,
}

/// A link's Runge-Kutta bookkeeping for one substep.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Stage {
    /// The joint position at the substep's start.
    pub(crate) start: Option<JointPos>,
    /// The joint position and rate at the current Runge-Kutta step's start.
    pub(crate) q0: Option<JointPos>,
    pub(crate) qd0: DVec3,
    /// The weighted sums of the stages' rates and accelerations.
    pub(crate) sum_qd: DVec3,
    pub(crate) sum_qdd: DVec3,
    /// The free motion's displacement over the substep, and the rate it ended with.
    pub(crate) dq: DVec3,
    pub(crate) qd_free: DVec3,
}

/// A link's articulated-body quantities for the current substep (RBDA table 7.1).
#[derive(Clone, Copy, Debug)]
pub(crate) struct LinkDynamics {
    /// The link's reference point (its centre of mass when last computed), about which its spatial quantities are.
    pub(crate) at: DVec3,
    pub(crate) n: usize,
    pub(crate) s: [Sv; 3],
    pub(crate) c: Sv,
    pub(crate) ia: Si,
    pub(crate) pa: Sv,
    /// The bias force from pass 1, before the children's are added (for the readout).
    pub(crate) pa1: Sv,
    pub(crate) u: [Sv; 3],
    pub(crate) dinv: DMat3,
    pub(crate) tau: DVec3,
    /// The implicit spring-damper term added to `D` (`h c + h² k`).
    pub(crate) armature: f64,
    /// A motor's generalized force on the joint (first coordinate).
    pub(crate) drive: f64,
    /// The drive's fall in force per unit of joint rate, solved implicitly (`docs/decisions.md`, entry 4).
    pub(crate) drive_damping: f64,
    pub(crate) uu: DVec3,
    pub(crate) a: Sv,
    pub(crate) qdd: DVec3,
    /// Constraint impulses applied this substep, for the joint-load readout.
    pub(crate) impulse: Sv,
    pub(crate) joint_impulse: DVec3,
    /// The ratio couplings' share of `joint_impulse`: a gear mesh's torque acts on the gear, not through its
    /// bearing, so the joint-load readout leaves it out.
    pub(crate) mesh_impulse: DVec3,
    /// Scratch for impulse propagation.
    pub(crate) sp: Sv,
    pub(crate) su: DVec3,
    pub(crate) dirty: bool,
    pub(crate) dv: Sv,
    pub(crate) dqd: DVec3,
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
            u: [Sv::ZERO; 3],
            dinv: DMat3::IDENTITY,
            tau: DVec3::ZERO,
            armature: 0.0,
            drive: 0.0,
            drive_damping: 0.0,
            uu: DVec3::ZERO,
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
        }
    }
}

/// A tree of links.
#[derive(Clone, Debug, Default)]
pub(crate) struct Tree {
    /// Links in topological order: every parent before its children. Empty when the tree has been dissolved.
    pub(crate) links: Vec<Link>,
    /// A free root's angular velocity and centre-of-mass velocity (world).
    pub(crate) root_w: DVec3,
    pub(crate) root_v: DVec3,
    /// The free root's spatial velocity about its centre of mass, and its articulated inertia's inverse.
    pub(crate) root_sv: Sv,
    pub(crate) root_ia_inv: Si,
    pub(crate) asleep: bool,
    pub(crate) still_time: f64,
    pub(crate) root_rk: RootStage,
}

/// The free root's Runge-Kutta bookkeeping for one substep (centre-of-mass position and velocity, rotation and
/// angular velocity).
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct RootStage {
    pub(crate) start: Pose,
    pub(crate) pose0: Pose,
    pub(crate) w0: DVec3,
    pub(crate) v0: DVec3,
    pub(crate) sum_v: DVec3,
    pub(crate) sum_w: DVec3,
    pub(crate) sum_a: DVec3,
    pub(crate) sum_alpha: DVec3,
    pub(crate) dx: DVec3,
    pub(crate) dth: DVec3,
    pub(crate) v_free: DVec3,
    pub(crate) w_free: DVec3,
}

impl Tree {
    /// A one-link tree for a lone body.
    pub(crate) fn single(body: usize, pose: Pose, mass: f64, inertia: DVec3, w: DVec3, v: DVec3) -> Self {
        let link = Link {
            body,
            parent: Parent::Free,
            joint: None,
            q: JointPos::None,
            qd: DVec3::ZERO,
            pose,
            mass,
            inertia,
            force: DVec3::ZERO,
            torque: DVec3::ZERO,
            v: Sv::ZERO,
            dyn_: LinkDynamics { at: pose.position, ..LinkDynamics::default() },
            rk: Stage::default(),
        };
        Self { links: vec![link], root_w: w, root_v: v, ..Self::default() }
    }

    /// Whether the root floats free (no joint to the world).
    pub(crate) fn is_free(&self) -> bool {
        self.links.first().is_some_and(|l| l.parent == Parent::Free)
    }

    /// The world velocity of a body point at `p` on link `i`, from the current substep's spatial velocities.
    pub(crate) fn point_velocity(&self, i: usize, p: DVec3) -> DVec3 {
        self.links.get(i).map_or(DVec3::ZERO, |l| l.v.point_velocity(p - l.dyn_.at))
    }

    /// Kinetic energy, for sleeping and for tests.
    pub(crate) fn kinetic_energy(&self) -> f64 {
        self.links
            .iter()
            .map(|l| {
                let ic = world_inertia(l.pose.rotation, l.inertia);
                let i = Si::rigid(l.mass, l.pose.position - l.dyn_.at, ic);
                0.5 * l.v.dot(i.mul_motion(l.v))
            })
            .sum()
    }
}

/// A body's central inertia in world axes, `R diag(I) Rᵀ`.
pub(crate) fn world_inertia(rotation: DQuat, principal: DVec3) -> DMat3 {
    let r = DMat3::from_quat(rotation);
    r * DMat3::from_diagonal(principal) * r.transpose()
}
