//! Mechanical level of detail (`docs/design/lod-mechanical.md`; plan 1.38): what a machine's bodies and joints become
//! when it is far away or stands still.
//!
//! - [`Locker`] locks its joints while nothing moves them, so that a parked or travelling machine is stepped as the few
//!   rigid parts it is, and hands each back the moment its load asks.
//! - [`ReducedTree`] stands in for a vehicle's suspension: a slide on each wheel with the linkage's own spring, damper
//!   and mass, and the linkage put back where the wheels' travels have it when the vehicle is near again.
//! - [`Pace`] steps a far machine at 60 or 30 Hz, and brings it up to the clock before anything meets it.
//! - [`Ease`] steps a machine once a frame, near or far, while nothing in it speeds up or rocks.

mod ease;
mod linkage;
mod lock;
mod pace;
mod reduced;

pub use ease::{Ease, FRAME, FRAMES, QUIET};
pub use lock::{LOCK_AFTER, LOCK_BELOW, LOCK_SHARE, Lockable, Locker};
pub use pace::{Pace, guards_meet};
pub use reduced::{ReduceError, ReducedTree, Vehicle, Wheel};
