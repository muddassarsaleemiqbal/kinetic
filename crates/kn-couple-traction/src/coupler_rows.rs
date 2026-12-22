//! Couplers between two vehicles, each a row along the line between their hitches.
//!
//! A knuckle coupler ([`Coupler`]; `rail.md` §5.2; `tyres-tracks-rail.md` §4.2) is free in its slack, then its
//! friction draft gear either way, and its shank past the gear's solid stop; shearing above its knuckle's load. A
//! screw coupling ([`Buffered`]; `rail.md` §5.1) pulls through its hook's drawgear past its slack and pushes through
//! two side buffers, each a friction spring of its own, loaded in buff only.
//!
//! The draft gear is `kn_rail::coupler`'s friction spring: it closes along its loading line from the preload to the
//! solid force and opens along the share of it the gear returns (Cole, "Longitudinal train dynamics", in Iwnicki,
//! *Handbook of Railway Vehicle Dynamics*, 2006, ch. 9). Between the two lines its wedges stick and only the shank's
//! steel gives, so the row is one compliant row along the line between the two hitch points, set each step on the
//! branch the gear is on (`gear.rs`):
//!
//! - **in its slack:** a one-sided stop at the slack's end, at the shank's stiffness, holding up to the preload;
//! - **closing:** the loading line's slope in series with the shank, from the force the gear stands at;
//! - **sticking:** the shank alone, the force held between the two lines;
//! - **opening:** the returned slope in series with the shank, down from the opening line.
//!
//! At the end of a track a vehicle's buffers meet a stop, built fast or sliding on its rails ([`BufferStop`], `stop.rs`).
//!
//! A buffer's ring spring is the same loop, one way. After each step the gear's closure is read back from the hitches'
//! separation less the shank's stretch, and the branch from the hitches' rate and where the force stands between the
//! lines. The shank's stiffness is the part's own (its steel's `E A / L`); the car body's centre sill in series with it
//! is left out.

mod gear;
mod hitch;
mod link;
mod rub;
mod screw;
mod stop;
#[cfg(test)]
pub(crate) mod tests;

pub use hitch::Coupler;
pub use link::Hitch;
pub use screw::{Buffered, Buffers};
pub use stop::BufferStop;
