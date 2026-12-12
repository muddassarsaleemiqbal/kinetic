//! The background-load harness (`docs/PLAN.md` §17.3; decisions §27): the core stress gate's budgets are in-game wall
//! time, measured while the rest of the game's frame runs beside the simulation. This stands that rest in for, at the
//! thread plan's QoS classes (`docs/design/rendering.md` §3.5), so a scene's time is read with the cores taken as the
//! game takes them.
//!
//! [`Harness::start`] spawns the stand-ins; dropping it stops them. [`plan_pool`] makes the global thread pool the
//! simulation's, as the thread plan sizes and classes it.

mod harness;

pub use harness::{Harness, STANDINS, Share, Standin, classes, plan_pool, planned};
