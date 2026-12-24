//! A 16 t articulated wheel loader (`docs/catalogue/coverage-machines.md`, WL; decisions §1051 to §1056, §1058): a 6.7 L diesel through a converter
//! and a powershift box to four 23.5R25 tyres, steered by folding in its middle, with a 3 m³ bucket on Z-bar arms.
//!
//! - `geometry`: the arms' and the Z-bar's pins.
//! - `build`: its bodies, its joints and its rams.
//! - `oil`: one pump for the steering first, then the arms and the bucket; ride control.
//! - `scale`: its payload weigher.
//! - `driver`: the man who loads with it, on a Y between a pile and where he tips.
//! - `cab`: the loader at work on a site, by its driver or by a person.
//! - `yard`: the ground it works on, and the pile.
//! - `machine`: all of it together, in its driver's hands. Its brakes are `machines::wet_brakes`'s discs in oil.

mod build;
mod cab;
mod driver;
mod geometry;
mod machine;
mod oil;
mod scale;
#[cfg(test)]
mod tests;
pub(crate) mod yard;

pub use build::{Bodies, Frame};
pub use cab::{Cabs, Grip, Truck, Worker};
pub use driver::{Driver, Leg, Shuttle, down_to};
pub use machine::{Hands, Loader, MASS, Reading};
