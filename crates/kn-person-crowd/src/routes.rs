//! Daily routes and the schedules along them (`person-body-balance.md` §5: LOD3's `s(t) = s₀ + v Δt` along the town
//! and work route graph).
//!
//! - [`Route`]: a polyline on the ground plane, walked by arc length.
//! - [`Schedule`]: out along the route, a dwell, back, a dwell, repeating each period; the arc length, the
//!   velocity and the time spent walking are closed-form functions of time.
//! - [`Plan`]: one citizen's route, schedule, side of the way and stature.
//! - [`scatter`]: plans for a population from a seed.

mod plan;
mod route;
mod schedule;

pub use plan::{Plan, scatter};
pub use route::Route;
pub use schedule::Schedule;

#[cfg(test)]
mod tests;
