//! A train's air brake on its wheels (`rail.md` §5.2, §7; plan 1.14): the brake rigging turning a cylinder's pressure
//! from `kn-net-fluid`'s distributor into each wheelset's brake torque ([`Rigging`]) and the
//! heat it leaves in its wheels ([`Rubbed`]), and the brake hose between two
//! wagons, which parts when their knuckle shears and vents the pipe on both sides, so both halves of a parted train
//! brake at once ([`Hose`]). And a truck's: its chamber's push to its drum's torque ([`SCam`]). And a car's: its wheel cylinder's
//! ([`Shoes`]). And a trailer's: a magnet that the drum drags ([`Magnet`]), and its wiring ([`BrakeLead`]).

mod heat;
mod hose;
mod lead;
mod magnet;
mod rigging;
mod scam;
mod shoes;
#[cfg(test)]
mod tests;

pub use heat::Rubbed;
pub use hose::Hose;
pub use lead::BrakeLead;
pub use magnet::{Controller, Magnet, MagnetSpec};
pub use rigging::{Lining, Rigging};
pub use scam::SCam;
pub use shoes::{Shoe, Shoes, Stands};
