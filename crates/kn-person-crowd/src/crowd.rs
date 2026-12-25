//! Everyone in the crowd, at whichever level they are, and the hand-offs between levels.
//!
//! - [`Crowd`]: the people, the kinematic tier stepped at 30 Hz, the statistical tier's analytic state, and the
//!   level checks that move people between tiers.
//! - [`Handoff`]: the state that crosses a boundary: the ground point under the body, its velocity, the heading and
//!   the gait's phase.

mod agent;
mod world;

pub use agent::{AgentId, Handoff, Transition};
pub use world::{BREADTH, Crowd, RATE};

#[cfg(test)]
mod tests;
