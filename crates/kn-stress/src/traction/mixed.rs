//! C1, a hundred vehicles on mixed ground (`tyres-tracks-rail.md` §6.1): T2's field and lanes (`terrain.md` §7.1),
//! its ground now laid in bands across the lanes, and its rigs now 4×4 pickups on their own tyres.
//!
//! The field is asphalt at both ends, where the lanes turn, and soft in the middle: gravel, then T2's heavy clay at
//! 40 % moisture, then snow, each band crossed by every lane's two straights, so that two fifths of every lap is on
//! asphalt and a fifth on each of the others, and every tyre goes from hard ground to soft and back four times a lap.
//! Each asphalt end has a raised crossing on its straights, a table 3 m long behind 100 mm kerbs, which every wheel
//! climbs and drops off.
//!
//! Each pickup ([`vehicle`]) is a body on four trailing arms, sprung and damped at their pivots, its front wheels on
//! steered knuckles at the arms' ends, each wheel on its own tyre (`kn_couple_traction::GroundTyre`, an LT265/75R16)
//! with its brake. Its driver ([`drive`]) steers it round its lane by the Stanley rule through its knuckles, holds its
//! wheels to the speed its place on the path asks, and once a lap brakes it to a stop at a line on the asphalt, holds
//! it there on its brakes and pulls away again.

mod drive;
pub(crate) mod ground;
pub mod scene;
mod vehicle;

pub(crate) use ground::{bands_from, crossings};
pub use scene::{BUDGET, Reading, Scene, determinism, measure, round_trip};
pub(crate) use scene::{Gauge, pickups, round};
pub use vehicle::Pickup;
pub(crate) use vehicle::{BODY as OUTLINE, MAKE as PICKUP};

#[cfg(test)]
mod bogs;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod trip;
