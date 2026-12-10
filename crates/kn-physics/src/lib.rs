//! Kinetic's rigid-body core (plan, section 5.1): one articulated multibody solver.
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

mod articulation;
mod joint;
mod mass;
mod material;
mod pose;
pub mod profile;
mod spatial;
mod structure;
mod world;

pub use joint::{Compliance, Drive, Effort, JointDesc, JointFriction, JointKind, JointMotion, Member};
pub use kn_geom::Shape;
pub use mass::MassProperties;
pub use material::Material;
pub use pose::Pose;
pub use structure::{JointLoad, Section, Stress};
pub use world::topology_api::TeleportError;
pub use world::{BodyDesc, BodyId, BodyKind, CouplingDesc, CouplingId, JointError, JointId, Settings, World};

#[cfg(test)]
mod tests;
