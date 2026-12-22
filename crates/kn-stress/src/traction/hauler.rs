//! An articulated hauler: a six-wheel-drive dump truck of the 25 t class, as quarries run them (plan 1.41's site,
//! `lod.md` §5.1's L3).
//!
//! Its front frame (engine, cab and the front axle) and its rear frame (body and load on two bogie beams) meet at a
//! joint that steers and lets one roll against the other, so all six wheels stay on rough ground. It has no steered
//! wheels: two cylinders fold it at the joint, and it follows its road by pure pursuit. Open differentials give all six
//! wheels the same torque. Its tyres are 23.5R25s on the terrain's ground (`kn_couple_traction::GroundTyre`).
//!
//! Its bed carries its load as a part of the rear frame: a crew's excavator filling a truck and the truck tipping are
//! scene T6's (`crate::terrain::hauler`), on rigid wheels.

mod build;
mod drive;

pub(crate) use build::Hauler;
pub(crate) use drive::SPEED;

#[cfg(test)]
mod tests;
