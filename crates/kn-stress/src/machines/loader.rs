//! A 16 t articulated wheel loader (`docs/catalogue/coverage-machines.md`, WL; decisions §1051 to §1056, §1058): a 6.7 L diesel through a converter
//! and a powershift box to four 23.5R25 tyres, steered by folding in its middle, with a 3 m³ bucket on Z-bar arms.
//!
//! - `geometry`: the arms' and the Z-bar's pins.
//! - `build`: its bodies, its joints and its rams.
//! - `oil`: one pump for the steering first, then the arms and the bucket; ride control.
//! - `brakes`: discs in oil, worked by accumulators, and a parking brake that springs put on.
//! - `driver`: the man who loads with it, on a Y between a pile and where he tips.
//! - `cab`: the loader at work on a site, by its driver or by a person.
//! - `yard`: the ground it works on, and the pile.
//! - `machine`: all of it together, in its driver's hands.

mod brakes;
mod build;
mod cab;
mod driver;
mod geometry;
mod machine;
mod oil;
#[cfg(test)]
mod tests;
pub(crate) mod yard;

pub use brakes::{BrakeGauge, Brakes};
pub use build::{Bodies, Frame};
pub use cab::{Cabs, Grip, Worker};
pub use driver::{Driver, Leg};
pub use machine::{Hands, Loader, MASS, Reading};
