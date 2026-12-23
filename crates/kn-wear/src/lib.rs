//! Wear of built parts from the work they do (plan 1.28; `damage-wear-wear-faults.md` §2).
//!
//! - [`brake`]: brake pads by Archard's law, faster and slipperier past their fade onset.
//! - [`disc`]: brake discs worn thin, and cracked and warped by water on them while they are hot.
//! - [`bearing`]: rolling bearings by ISO 281's modified rating life, consumed revolution by revolution.
//! - [`bush`]: plain pins and bushes by Archard's pressure-times-sliding law, their clearance growing.
//! - [`edge`]: cutting edges and teeth by Rabinowicz's abrasion, their tips rounding.
//! - [`insulation`]: winding and cable insulation by IEC 60085's Arrhenius ageing.
//! - [`brake_fluid`]: glycol brake fluid taking up water and boiling lower (FMVSS 116).
//! - [`hose`]: hoses ageing, fatiguing under pressure spikes, weeping and bursting.
//! - [`dirt`]: dirt in a circuit's oil, its ISO 4406 code, and the pump it grinds open.
//! - [`filter`]: liquid and air filters loading with dirt until they restrict or bypass.
//! - [`seal`]: a cylinder's seals wearing through their squeeze until oil passes them.
//! - [`silt`]: fines packing round a spool that stands still, until it sticks.
//! - [`mount`]: rubber mounts hardening with age, cracking as they work, and tearing.
//! - [`contact`]: switching contacts eroding by Holm's arc law and welding on inrush.
//! - [`clutch`]: dry clutches wearing from slip energy, their bite point moving.
//! - [`lot`]: how the parts of a lot spread about their rated lives, each by its own number.
//! - [`oil_discs`]: brake discs in oil that heat it on a long hill, fade and glaze.
//! - [`universal`]: a universal joint's needles and a constant-velocity joint's balls, and the boot that keeps their grease in.
//! - [`oil`]: sump oil oxidising, shearing thin and carrying soot.

mod ageing;
pub mod bearing;
pub mod brake;
pub mod brake_fluid;
pub mod bush;
pub mod clutch;
pub mod contact;
pub mod dirt;
pub mod disc;
pub mod edge;
pub mod filter;
pub mod hose;
pub mod insulation;
pub mod lip;
pub mod lot;
pub mod mount;
pub mod oil;
pub mod oil_discs;
pub mod seal;
pub mod silt;
pub mod slew;
pub mod universal;

pub use bearing::{Bearing, BearingStage, Rolling};
pub use brake::Pad;
pub use brake_fluid::{BrakeFluid, Grade};
pub use bush::{BallStud, Bush};
pub use clutch::{Clutch, Cover};
pub use contact::{Contact, Load};
pub use dirt::{Dirt, PumpWear};
pub use disc::Disc;
pub use edge::Edge;
pub use filter::{Filter, Pass};
pub use hose::{Elastomer, Hose};
pub use insulation::Insulation;
pub use lot::Lot;
pub use mount::RubberMount;
pub use oil::Oil;
pub use oil_discs::{OilDiscSpec, OilDiscs};
pub use seal::Seal;
pub use silt::Silt;
pub use universal::{JointRating, WornJoint};

#[cfg(test)]
mod tests;
