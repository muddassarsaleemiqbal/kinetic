//! Flooding of a built hull's watertight compartments (`docs/design/air-water-hydro.md` §6; plan 1.23): how much
//! water is in each, where it lies and where its free surface is, and how fast water passes each opening.
//!
//! - [`sounding`]: a compartment's water level, the water's centre and its free surface's area and second moments,
//!   from the compartment's own closed shell clipped exactly at the level.
//! - [`opening`]: a breach, door or hatch, and the flow through it: the orifice law under water, the weir law over
//!   its sill.
//! - [`transfer`]: the exact pairwise square-root step, which moves water through one opening over a step and stops
//!   at equal levels, with no reversal.
//! - [`air`]: the air a room without a vent shuts in over its water, which holds the sea out and bubbles away.
//! - [`bulkhead`]: a wall between two rooms, that folds under the water on one side of it.
//! - [`flooding`]: a hull's compartments and openings stepped together against the sea.
//! - [`hydrolock`]: water drawn in through an engine's air intake, and the cylinder it locks: the piston's stop and
//!   the rod's load against Euler's.
//! - [`slosh`]: a compartment's first sloshing mode, a damped oscillator driven by the hull's roll and sway.
//! - [`stability`]: where a flooded hull floats at a heel and its righting arm, the water held counted as added
//!   weight or the compartments open to the sea as lost buoyancy.
//!
//! The free-surface effect is the water's own centre, moved as the free surface lies flat in a heeled hull; it is
//! counted once (IMO 2008 Intact Stability Code, Part B §3.1), never again as `ρ g I_FS sin φ`.
//!
//! The crate is water geometry and flow alone: no bodies, no world, no Bevy (`airwater` group). Every law cites its
//! published source in its module's doc comment; nothing is taken from any game.

pub mod air;
pub mod bulkhead;
pub mod flooding;
pub mod hydrolock;
pub mod opening;
pub mod slosh;
pub mod sounding;
pub mod stability;
pub mod transfer;

pub use bulkhead::Bulkhead;
pub use flooding::Flooding;
pub use hydrolock::{Cylinder, Induction, Intake};
pub use opening::{Opening, Room};
pub use slosh::{Motion, Slosh};
pub use sounding::{Compartment, Moments, Sounding};
pub use stability::{Floating, Ship, float, float_at};
pub use transfer::{Pocket, Side};
