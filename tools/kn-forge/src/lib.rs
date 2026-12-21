//! The forge, v0 (plan 1.42; `docs/design/consistency.md` §1.3, tool 40): the game's command line, headless. It runs
//! any monster scene of any design (the core gate's A to I, terrain's T, traction's C, machines' M, air and water's
//! AW, damage's DW, weather's W, the person's P), built by the same `kn-stress` code the game's labs build, against its budget, and
//! reports each run in one form, as text and as JSON.
//!
//! - [`family`]: every design's scenes, each behind one table of functions ([`Family`]).
//! - [`report`]: one run, measured ([`Report`]): its budget lines, notes, hash and thread check.
//! - [`contain`]: a scene that panics is reported as a fault, beside its crash report (`kn-crash`), and the run goes on
//!   to the next.
//! - [`args`] and [`cli`]: the command line (`kn-forge list`, `run`, `hash`).
//!
//! No Bevy: the forge is a tool (rank 40) and uses only the groups below the game.

pub mod args;
pub mod cli;
pub mod contain;
pub mod family;
pub mod report;

pub use family::{FAMILIES, Family, Opts};

/// The build the forge was made from (`build.rs`), as the game's stamp.
pub const STAMP: &str = env!("KINETIC_STAMP");
pub use report::{Check, Line, Report, Trip};
