//! Trees in the world (`docs/design/world-buildings-vegetation.md` §2.4, `docs/PLAN.md` §20.5): obstacles that push back as wood
//! and roots do.
//!
//! - **A standing tree costs nothing.** It has no body until something that moves comes near it or the wind loads it, and loses it
//!   again once it is still ([`Tree`]).
//! - **Raised**, it is one body, its stem and its crown's weight, on a ball at its foot, and two springs hold it up with what its roots
//!   and its stem give (`kn_tree::Anchorage`); the roots' share of that they never give back.
//! - **What runs into it** meets a crush row (`touch.rs`) whose force is the most its stem bears at that height and whose stroke is
//!   the work its wood takes to break there: a vehicle's front folds first where it is the weaker ([`Mover`]). A slow push
//!   instead leans the whole tree until its roots let go.
//! - **How it goes** ([`How`]): snapped at the foot or, by a gale, some way up; turned out with its roots; or sawn, over a hinge of
//!   wood left towards its fall. It leaves a stump where there is one, and a log that is a body like any other.
//!
//! - **Felled as it is done** ([`Feller`]): sawn from the back towards its notch, it closes on the bar where it leans back until wedges lift it, goes when its hinge gives, or splits up its grain.
//! - **On a line** a tree that falls is held up by the wires ([`Wire`]) until they part.
//!
//! - **Cut up** ([`Sawing`]): a log is sawn across under its own weight, which closes the kerf on the bar or opens it, and parts in two.
//!
//! No Bevy.

mod buck;
mod fall;
mod feller;
mod line;
mod look;
mod raise;
mod split;
mod touch;
mod tree;

pub use buck::{Log, Sawing};
pub use feller::{Feller, Work};
pub use line::{Hangs, Wire};
pub use look::Look;
pub use touch::Mover;
pub use tree::{Air, Down, Halves, How, Planted, Tree};

#[cfg(test)]
mod tests;
