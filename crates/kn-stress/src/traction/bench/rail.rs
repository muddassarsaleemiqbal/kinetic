//! Bench 5, rail wheels (`tyres-tracks-rail.md` §8.2; `rail.md` §2–§6), ten stations on the profiles the freight train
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
//! - **Ride** ([`Ride`]): a wagon on its Y25 bogies' springs, empty or full, or a coach on its two sets, over track of any of
//!   FRA's six classes: past its critical speed it hunts from side to side on its wheels' cones.
//! - **Turnout** ([`Turnout`]): a wagon through a 1:9 turnout at 40 km/h, whose blades can be thrown under it: its
//!   bogies part, one on each route. Its frog's check rails can be taken up, and a wheel then picks the nose.
//! - **Diamond** ([`Diamond`]): the wagon over a second track that crosses its own at a right angle, 1 in 8 or 1 in 20. The flatter it is the longer nothing leads a wheel over the gap in
//!   the rail, and at 1 in 20 its check rails no longer keep it on.
//! - **Siding** ([`Siding`]): a loaded wagon shunted to and fro round a tight curve, part of it on rotten sleepers: its flanges push the
//!   rails apart until a wheel drops between them.
//! - **Weather** ([`Sunny`]): the same wagon to and fro over welded track that buckles in the heat and breaks in the frost.
//! - **Hot box** ([`Burning`]): a full wagon with a broken axle bearing: it warms for the better part of an hour, seizes, and in two minutes more its axle has
//!   burnt off and the bogie comes down.
//! - **Road** ([`Road`]): a level crossing with half barriers, a train that sets it off, and a car that waits, breaks down on the track or drives through.
//! - **Shunt** ([`Shunt`]): a battery locomotive with a motor geared to each axle draws a wagon off fallen leaves, through
//!   points that a machine throws and into a buffer stop that slides along its rails.

mod burning;
mod climb;
mod diamond;
mod leaves;
mod lone;
mod ride;
mod road;
mod shunt;
mod siding;
mod stock;
mod sway;
#[cfg(test)]
mod tests;
mod turnout;
mod welded;

pub use burning::{Burning, Reading as Burnt};
pub use climb::Climb;
pub use diamond::{Angle, Diamond, Reading as Crosses};
pub use leaves::Leaves;
pub use ride::{Load, Reading as Rode, Ride, Setting as Riding};
pub use road::{Driver, Reading as Crossed, Road};
pub use shunt::{Geared, SHUNTER, Shunt};
pub use siding::{Siding, Sleepers};
pub use sway::{Sway, Tread};
pub use turnout::Turnout;
pub use welded::{Ends, Reading as Warmed, Season, Sunny};
