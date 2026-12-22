//! What hitches one machine to another, or to its load, in the world (`docs/PLAN.md` §17.6a).
//!
//! - [`coupling`]: a jaw that closes on an eye once the eye is driven into it: a coupling head on its ball, a fifth
//!   wheel on its kingpin, a pintle or a crane's hook on its ring. It latches by where the two are, holds as its kind
//!   does, gives way past its rating and lets go when it is told and not loaded.
//! - [`grade`]: how strong couplings are, from the rules they are made to.
//! - [`overrun`]: a trailer braked by its own push on its coupling, its reversing drums and breakaway cable.
//! - [`sheave`]: the pull a rope loses over a sheave as it turns it.
//!
//! No Bevy.

pub mod coupling;
pub mod grade;
pub mod overrun;
pub mod sheave;

pub use coupling::{Coupling, Event, Eye, Held, Hold, Jaw, State};
pub use grade::Grade;
pub use overrun::{Breakaway, Overrun};
pub use sheave::SheaveLoss;

#[cfg(test)]
mod tests;
