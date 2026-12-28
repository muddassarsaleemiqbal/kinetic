//! Kinetic's rigid-body core (plan, section 5.1): one articulated multibody solver, and the thin world over the
//! physics crates (plan, section 19.2): it owns the state and runs each step (detection, the substeps, the
//! readout, breaking and sleep), the islands, the teleport and the thread pool, and re-exports what a user needs.
//!
//! Its layers, each a crate with no Bevy: `kn-geom` (shapes), `kn-body` (bodies, materials, poses), `kn-structure`
//! (members and stresses), `kn-articulation` (trees and joints), `kn-contact` (detection) and `kn-constraint` (the
//! solvers). It depends only on them and the foundation.
//!
//! - **Bodies** get their mass and inertia from their [`Shape`] and [`Material`].
//! - **Joints** ([`JointDesc`]: fixed, hinge, slider, ball, with limits, dry friction and a spring-damper) join
//!   bodies into trees solved in reduced coordinates by Featherstone's articulated-body algorithm, so a chain of
//!   fifty links cannot stretch. A joint that closes a loop is held by constraint rows instead.
//! - **Couplings** ([`CouplingDesc`]) tie joints by ratios: gears, belts, chains, racks and differentials.
//! - **Contacts** come from parry's collision detection and are solved by soft projected Gauss-Seidel; the joints'
//!   limits, friction, loops and couplings are solved exactly, block by block; every step is substepped and its
//!   active rows are projected back onto their positions (`docs/decisions.md`, entry 2).
//! - **Loads and stresses:** every joint reports the force and moment it transmits ([`World::joint_load`]),
//!   straight from the solver; a joint holding a [`Member`] reports its axial, bending and torsion stresses
//!   ([`World::joint_stress`]) and breaks when they pass the material's ultimate strength.
//! - **Teleport** ([`World::teleport`]) is the only way to set a body's state from outside, and it resets every
//!   history that depends on it.
//! - **Deterministic:** the same inputs give bit-identical results run to run: `libm` for transcendental functions,
//!   no hash-map iteration, no wall clock.
//!
//! Units: scalars are `kn-units` types; vectors are `kn-math`'s `DVec3` in SI units (metres, m/s, rad/s,
//! newtons, newton metres), world y up.

pub mod limits;
mod world;

pub use kn_articulation::{
    Bushing, Compliance, Drive, Effort, ExternalKind, JointDesc, JointFriction, JointKind, JointMotion, Mount,
    Mounting, Snubber,
};
pub use kn_body::{Assembly, Film, MassProperties, Material, Pose, friction, profile};
pub use kn_constraint::{Settings, through};
pub use kn_contact::probe::Face;
pub use kn_geom::{Part, Parts, Shape, Skin};
pub use kn_rope::{Anchor, Drum, Grip, Place as RopePlace, Sense, Sheave, Spool as RopeSpool, TwoBlock};
pub use kn_structure::{Bent, Ductility, JointLoad, Member, Section, Stress, Unheld};
pub use limits::BodyError;
pub use world::{
    AbsorbError, Absorbed, AddedInertia, BallLimits, BodyDamping, BodyDesc, BodyExport, BodyId, BodyKind, BodyLoad,
    Burden, Cargo, CargoCounts, ContactLayers, CouplingDesc, CouplingId, Export, Extent, ExternalRowId, Held,
    JointError, JointExport, JointId, LoadCount, LoadIndex, LockError, MOST_ROW_JOINTS, MachineRefusal, MountForce,
    Notebook, Notes, Payload, Piece, Placed, PlainBearing, Quicker, RopeDesc, RopeExport, RopeId, RowPush, RowSide,
    StandIn, SwapError, Swapped, TeleportError, Touch, World, set_thread_start, wide,
};

#[cfg(test)]
mod tests;
