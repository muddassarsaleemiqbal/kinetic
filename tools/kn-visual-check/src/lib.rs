//! `kn-visual-check` (tool 40; `docs/design/look-stability.md` §4): finds the frames that do not belong.
//!
//! It films every bench of every lab as the agent player ([`film`]) and looks through the clips for what the first
//! game's owner saw: a mesh gone for a frame, surfaces that fight, a body drawn out of its place, a black speck where a
//! number went bad, or nothing at all ([`still`], [`moving`], [`hole`], [`empty`]), and a picture that changes when the same bench stands 60 km from
//! the world's origin ([`twin`]). What no film shows, a mesh that is not whole or something
//! left behind, the run itself writes ([`inside`]). [`played`] presses every key of a bench and looks at what each leaves. [`mashed`] presses them in an order nobody chose. [`report`] writes what was found, each with its frames cut out, and [`before`] lets a run that was stopped go on.
//!
//! The arithmetic is plain and has no Bevy in it, so it also runs on a film from anywhere else.

pub mod before;
pub mod cluster;
pub mod empty;
pub mod fault;
pub mod film;
pub mod frame;
pub mod hole;
pub mod inside;
pub mod mashed;
pub mod moving;
pub mod played;
pub mod report;
pub mod still;
pub mod twin;

#[cfg(test)]
mod tests;
