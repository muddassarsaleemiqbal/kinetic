//! The world: bodies, joints and couplings, stepped by one solver.
//!
//! Each step runs `substeps` substeps. A substep integrates every awake tree's velocities by the articulated-body
//! algorithm, solves the contact, limit, loop and coupling constraints by soft projected Gauss-Seidel (Catto,
//! "Solver2D", 2024: a soft step with relaxation), integrates positions, and relaxes. The last substep's
//! constraint impulses feed the joint-load readout. Collision detection runs once a step with a speculative margin.
//!
//! Nothing outside the solver writes a body's state except [`World::teleport`], which resets every history that
//! depends on it.

mod api;
mod block;
mod broad;
mod contact;
mod contact_set;
mod islands;
mod lone;
mod now;
mod pool;
mod project;
mod readout;
mod rows;
mod solve;
mod step;
mod topology;
/// Re-exported teleport error.
pub mod topology_api {
    pub use super::topology::TeleportError;
}

pub use api::{BodyDesc, BodyKind, CouplingDesc, Settings};

use kn_math::DVec3;
use parry3d_f64::shape::SharedShape;

use crate::articulation::Tree;
use crate::joint::JointDesc;
use crate::pose::Pose;
use crate::structure::{JointLoad, Stress};
use crate::{Material, Shape};

/// A body in a [`World`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BodyId(pub(crate) usize);

/// A joint in a [`World`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct JointId(pub(crate) usize);

/// A ratio coupling (gears, belt, chain, rack, differential) in a [`World`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CouplingId(pub(crate) usize);

/// Why a joint or coupling could not be made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointError {
    /// A body id that is not in this world, or was removed.
    NoSuchBody,
    /// Both bodies are static.
    BothStatic,
    /// A joint that closes a loop must be a ball, hinge or fixed joint.
    LoopKindUnsupported,
    /// A coupling term names a joint that is not a hinge or slider inside a tree, or is broken.
    NotCouplable,
    /// A coupling needs two or three terms.
    BadCouplingTerms,
    /// The two joint frames do not meet where the bodies stand now: the anchors are more than a millimetre
    /// apart, or the axes (all three, for a fixed joint or a slider) differ by more than a milliradian.
    FramesApart,
}

/// Where a body lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Place {
    Static(usize),
    Link { tree: usize, link: usize },
    Removed,
}

#[derive(Clone)]
pub(crate) struct BodyEntry {
    pub(crate) shape: Shape,
    pub(crate) material: Material,
    pub(crate) collider: SharedShape,
    pub(crate) place: Place,
}

/// Where a joint lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum JointPlace {
    /// A tree joint: the joint of this link.
    Tree {
        tree: usize,
        link: usize,
    },
    /// A loop-closing joint solved as constraint rows.
    Loop,
    Broken,
}

#[derive(Clone, Debug)]
pub(crate) struct JointEntry {
    pub(crate) desc: JointDesc,
    pub(crate) parent: usize,
    pub(crate) child: usize,
    pub(crate) place: JointPlace,
    pub(crate) load: JointLoad,
    pub(crate) stress: Option<Stress>,
    /// A loop joint's accumulated row impulses (3 linear, then up to 3 angular), kept across substeps.
    pub(crate) lambda: [f64; 6],
    /// A generalized drive force on the joint (a motor's torque), held until changed.
    pub(crate) drive: f64,
    /// The drive's fall per unit of joint rate (N·m·s/rad or N·s/m), solved implicitly.
    pub(crate) drive_damping: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct CouplingEntry {
    /// (joint index, coefficient) terms: `Σ cₖ qₖ` is held at its value when the coupling was made.
    pub(crate) terms: Vec<(usize, f64)>,
    pub(crate) rest: f64,
    pub(crate) lambda: f64,
    pub(crate) load: f64,
}

/// One contact point between two bodies, found at the start of a step and kept to the next for warm starting.
///
/// The anchors move with their bodies, but the normal stays fixed in world axes for the step (Catto, "Solver2D",
/// 2024, as in Box2D v3). A normal held in body a's axes turned with it: a shaft turning ten radians a step swung
/// its normal round, and a contact two metres off read as touching.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct ContactPoint {
    /// The anchor on body a, in a's coordinates.
    pub(crate) local_a: DVec3,
    /// The anchor on body b, in b's coordinates.
    pub(crate) local_b: DVec3,
    /// The world normal, from a to b, as found at the start of the step.
    pub(crate) normal: DVec3,
    /// The normal in a's coordinates, as the manifold was found (so a kept manifold can be turned with a).
    pub(crate) local_n: DVec3,
    pub(crate) friction: f64,
    pub(crate) features: (u32, u32),
    pub(crate) lambda_n: f64,
    pub(crate) lambda_t: [f64; 2],
}

/// The world.
#[derive(Clone)]
pub struct World {
    pub(crate) settings: Settings,
    pub(crate) bodies: Vec<BodyEntry>,
    /// Static bodies' poses, by static index, and their body index.
    pub(crate) statics: Vec<Pose>,
    pub(crate) static_bodies: Vec<usize>,
    pub(crate) trees: Vec<Tree>,
    pub(crate) joints: Vec<JointEntry>,
    pub(crate) couplings: Vec<CouplingEntry>,
    /// Contact points by body pair (lower index first), from the last step.
    pub(crate) contacts: contact_set::ContactSet,
    /// The contact set being built, kept for its storage.
    pub(crate) spare_contacts: contact_set::ContactSet,
    /// Each body at the step's start (`world/now.rs`).
    pub(crate) now: Vec<now::Now>,
    /// The awake trees at the last step's end, and how many trees there were then (`world/pool.rs`).
    pub(crate) awake_trees: usize,
    pub(crate) trees_counted: usize,
    /// The broad phase's grid of still bodies, kept from step to step.
    pub(crate) broad: broad::Broad,
    /// Bodies moved from outside (teleports), counted, so the still grid knows when to rebuild.
    pub(crate) moves: u64,
    /// The packed solver for lone bodies.
    pub(crate) lone: lone::Lone,
    /// Body pairs joined by a joint, which never collide (sorted).
    pub(crate) jointed: Vec<(usize, usize)>,
    /// Body pairs whose touching is modelled another way (a gear mesh's coupling), sorted.
    pub(crate) ignored: Vec<(usize, usize)>,
    /// Steps taken.
    pub(crate) steps: u64,
    /// Substeps in the current step: the settings' count, or more while something turns fast.
    pub(crate) substeps_now: usize,
    /// The constraint rows' buffer, reused every substep.
    pub(crate) row_buffer: Vec<rows::Row>,
    /// The joint rows' owners and blocks, kept through a step's substeps.
    pub(crate) block_cache: (Vec<rows::Owner>, Vec<block::Block>),
}
