//! Crowds (`docs/design/person-body-balance.md` §5; plan 1.35): townspeople and site crews at the two far levels of
//! detail, and the bands that move people between all four.
//!
//! - [`lod`]: the four levels (full body, reduced body, kinematic crowd, statistical citizen) and the distance bands
//!   with their ±5 m hysteresis.
//! - [`routes`]: daily routes as polylines on the ground and each citizen's schedule along one, whose position and
//!   gait phase are closed-form functions of time.
//! - [`grid`]: a deterministic spatial grid of cells sorted by cell and id.
//! - [`social_force`]: Helbing & Molnár's (1995) social force, the drive towards the schedule and the elliptical
//!   repulsion from other people.
//! - [`vehicles`]: walkers who give way to what drives through them.
//! - [`Crowd`]: everyone, the kinematic tier stepped at 30 Hz on any number of threads with the same result, the
//!   statistical tier analytic, and the hand-offs between tiers continuous in position, velocity and gait phase.
//!
//! The crate is on the foundation and `kn-person-motion`'s gait (`person` group, rank 13): the full and reduced bodies
//! are `kn-couple-person`'s, and they cross into and out of this crate as a [`Handoff`]. Vectors are `kn-math`'s
//! `DVec3`, y up, the ground plane x–z.

mod crowd;
pub mod grid;
pub mod lod;
pub mod routes;
pub mod social_force;
pub mod vehicles;

pub use crowd::{AgentId, BREADTH, Crowd, Handoff, RATE, Transition};
pub use lod::{Lod, LodPolicy};
pub use routes::{Plan, Route, Schedule};
pub use vehicles::Vehicle;
