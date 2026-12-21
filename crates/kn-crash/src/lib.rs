//! Crash reports (plan §22.4, plan 1.42): "a crash report is written if it happens anyway, and every crash becomes a
//! bug with a failing test". [`install`] sets a panic hook that writes each panic, as plain text, to a folder on the
//! machine (it is never sent anywhere; `interface-screens.md` §3) before the usual message is printed, so a crash in
//! the game or a tool leaves what an issue needs: the build, the thread, the message, where, and the backtrace.
//!
//! - [`report`]: one report, made and read back ([`Crash`], [`Report`]), and [`newest`] for the next launch's
//!   recovery card.
//! - [`hook`]: the panic hook, the folder it writes to ([`default_dir`]) and the last report it wrote
//!   ([`last_written`]), which a tool that contains a panic names beside the fault.
//!
//! A foundation crate with no dependencies, so the app, the tools and any crate may install or read it. It does not
//! touch the simulation: the time it reads is the wall clock's, for the report's name only.

pub mod hook;
pub mod report;

pub use hook::{default_dir, install, last_written};
pub use report::{Crash, Report, newest};
