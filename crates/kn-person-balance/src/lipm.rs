//! The linear inverted pendulum and its capture point (`person-body-balance.md` §2.1).
//!
//! A person's centre of mass at height `z` over a centre of pressure `p` moves as `ẍ = ω² (x − p)` with
//! `ω = √(g / z)` (Kajita et al., "The 3D linear inverted pendulum mode", IROS 2001). Its capture point
//! `ξ = x + ẋ / ω` (Pratt et al., "Capture point: a step toward humanoid push recovery", Humanoids 2006) obeys
//! `ξ̇ = ω (ξ − p)`: it runs away from the centre of pressure, and the person is balanced while it can be held inside
//! the support polygon. Horizontal vectors are `DVec3`s on the support plane, their `y` ignored.

mod pendulum;
mod polygon;
mod push;
mod release;
mod share;
mod step;
mod strategy;

pub use pendulum::{G, LOWEST_HEIGHT, Pendulum, capture_point, omega};
pub use polygon::SupportPolygon;
pub use push::{PushOutcome, push_recovery};
pub use release::{lean_release_limit, recovers_lean};
pub use share::{Contact, Push, share};
pub use step::{capture_step, walk_offset, zmp_target};
pub use strategy::{FootRange, Stance};

#[cfg(test)]
mod tests;
