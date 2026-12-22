//! Bench 5, rail wheels (`tyres-tracks-rail.md` §8.2; `rail.md` §2–§6), four stations on the profiles the freight train
//! C3 runs on ([`crate::traction::train::profile`]):
//!
//! - **Sway** ([`Sway`]): a lone wheelset under its axle boxes, set rolling 3 mm off its centre on straight track. Its
//!   cones steer it from side to side at Klingel's wavelength; nothing damps it, so the sway grows, sooner the faster
//!   it rolls, until its flanges strike. An S1002 wears as
//!   it goes, each metre standing for up to a thousand kilometres, and a lathe turns it to its own profile again.
//! - **Leaves** ([`Leaves`]): a six-axle locomotive and four wagons, the driver holding a tractive effort, through 600 m
//!   of crushed leaves in a storm's rain. Asked for more than the black film gives, its wheels spin; sanded, they bite again.
//! - **Climb** ([`Climb`]): the leading wheelset of a loaded wagon hauled round a 150 m curve while it is pushed
//!   outward. Past Nadal's limit its outer wheel climbs its flange and drops off its rail onto the sleepers.
//! - **Turnout** ([`Turnout`]): a wagon through a 1:9 turnout at 40 km/h, whose blades can be thrown under it: its
//!   bogies part, one on each route. Its frog's check rails can be taken up, and a wheel then picks the nose.

mod climb;
mod leaves;
mod lone;
mod stock;
mod sway;
#[cfg(test)]
mod tests;
mod turnout;

pub use climb::Climb;
pub use leaves::Leaves;
pub use sway::{Sway, Tread};
pub use turnout::Turnout;
