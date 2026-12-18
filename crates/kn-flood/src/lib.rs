//! Flooding of a built hull's watertight compartments (`docs/design/air-water-hydro.md` §6; plan 1.23): how much
//! water is in each, where it lies and where its free surface is, and how fast water passes each opening.
//!
//! - [`sounding`]: a compartment's water level, the water's centre and its free surface's area and second moments,
//!   from the compartment's own closed shell clipped exactly at the level.
//! - [`opening`]: a breach, door or hatch, and the flow through it: the orifice law under water, the weir law over
//!   its sill.
//! - [`transfer`]: the exact pairwise square-root step, which moves water through one opening over a step and stops
//!   at equal levels, with no reversal.
//! - [`flooding`]: a hull's compartments and openings stepped together against the sea.
//!
//! The free-surface effect is the water's own centre, moved as the free surface lies flat in a heeled hull; it is
//! counted once (IMO 2008 Intact Stability Code, Part B §3.1), never again as `ρ g I_FS sin φ`.
//!
//! The crate is water geometry and flow alone: no bodies, no world, no Bevy (`airwater` group). Every law cites its
//! published source in its module's doc comment; nothing is taken from any game.

pub mod flooding;
pub mod opening;
pub mod sounding;
pub mod transfer;

pub use flooding::Flooding;
pub use opening::{Opening, Room};
pub use sounding::{Compartment, Moments, Sounding};
pub use transfer::Side;
