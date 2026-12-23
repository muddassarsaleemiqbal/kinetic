//! What hitches one machine to another, or to its load, in the world (`docs/PLAN.md` §17.6a).
//!
//! - [`cable`]: a rope that tires over its sheaves, parts, and whips back.
//! - [`chain`]: lifting chain, that stays longer before it breaks, and what slings of it may lift.
//! - [`coupling`]: a jaw that closes on an eye once the eye is driven into it: a coupling head on its ball, a fifth
//!   wheel on its kingpin, a pintle or a crane's hook on its ring. It latches by where the two are, holds as its kind
//!   does, gives way past its rating and lets go when it is told and not loaded.
//! - [`grade`]: how strong couplings are, from the rules they are made to.
//! - [`gear`]: what shackles, hooks, wire slings and webs lose by how they are used.
//! - [`lashing`]: a strap over a load on a deck, which holds it by what it presses it down.
//! - [`overrun`]: a trailer braked by its own push on its coupling, its reversing drums and breakaway cable.
//! - [`sheave`]: the pull a rope loses over a sheave as it turns it.
//! - [`winding`]: a rope's turns on its drum, that sink into looser ones and kink when they are run off slack.
//!
//! No Bevy.

pub mod cable;
pub mod chain;
pub mod choker;
pub mod coupling;
pub mod gear;
pub mod grade;
pub mod lashing;
pub mod overrun;
pub mod sheave;
pub mod winding;

pub use cable::{Cable, Make, Parted};
pub use chain::Chain;
pub use coupling::{Coupling, Event, Eye, Held, Hold, Jaw, State};
pub use grade::Grade;
pub use lashing::{Edge, Lashing, Web};
pub use overrun::{Breakaway, Overrun};
pub use sheave::SheaveLoss;
pub use winding::Winding;

#[cfg(test)]
mod tests;
