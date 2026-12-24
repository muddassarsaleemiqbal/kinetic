//! The damage-and-wear monster scenes DW1–DW6 (`damage-wear.md` §5; plan 1.29), each timed against its damage-and-wear
//! budget (§5.2) and hashed on one thread and ten (§6). Each is crews in one shared world ([`Scene`]).
//!
//! - DW1 ([`dw1`]): twenty girder lines, 400 welded groups and 100,000 parts, collapsing once two columns a line are
//!   blasted.
//! - DW2 ([`dw2`]): a hundred cars piling up in four lanes, their crush zones folding in series, glass, radiators,
//!   fuses and bonnets.
//! - DW3 ([`dw3`]): forty cranes and excavators, their hot-spots, bearings, hoses, filters and paint over a year.
//! - DW4 ([`dw4`]): a hundred vehicles on a hill road, their brakes fading and their parts wearing, leaking and
//!   faulting.
//! - DW5 ([`dw5`]): ten fires under loaded steel frames, hoses and battery racks, fought a minute in.
//! - DW6 ([`dw6`]): a part of each of the others at once, in one world.
//!
//! The damage lab's benches (`damage-wear.md` §8.2) stand here too:
//! [`TestingMachine`], bench 1, [`CrashRig`], bench 2, [`FatigueRig`], bench 3, [`Workshop`], bench
//! 4, [`FireBay`], bench 5, and [`WornYard`], bench 7; [`Wreck`] and [`Sled`] are bench 2's other stations, what comes after a crash and who sits in one, and [`FireYard`] bench 5's.

mod barrel;
mod bay;
mod beams;
pub mod bench;
mod breathe;
mod budget;
mod collapse;
mod cranes;
mod crash;
mod crew;
mod doorskin;
mod drums;
mod everything;
mod fatigue;
mod fires;
mod fleet;
mod giving;
mod iron;
mod jammed;
mod jib;
mod keep;
mod lashed;
mod loom;
mod machine;
mod meadow;
mod parting;
mod pileup;
mod pole;
mod rams;
mod rigged;
mod sections;
mod seizing;
mod shutter;
mod sled;
mod supply;
mod unheld;
mod workshop;
mod worn;
mod wound;
mod wreck;
mod yard;

pub use barrel::{Barrel, BarrelReading};
pub use bay::{Called, Fighting, FireBay, Made, Reading, Watched};
pub use beams::{Tipping, Tubes};
pub use budget::{DamageBudget, DamageKind};
pub use collapse::{Structure, dw1};
pub use cranes::{Cranes, YEAR, dw3};
pub use crash::{Against, CrashRig, Impact};
pub use crew::{Count, Crew, DamageSplit, GRAVITY, PER_FRAME, STEPS, Scene, Step};
pub use doorskin::Skinned;
pub use drums::Compared;
pub use everything::dw6;
pub use fatigue::{FatigueRig, Wearing};
pub use fires::{Fires, dw5};
pub use fleet::{Fleet, dw4};
pub use giving::Drooped;
pub use iron::Snapped;
pub use jammed::Hung;
pub use jib::Standing;
pub use keep::round_trip;
pub use lashed::Tipped;
pub use loom::{Fitted, LoomReading};
pub use machine::{Gauge, Station, TestingMachine};
pub use meadow::{Meadow, MeadowReading};
pub use parting::Whipped;
pub use pileup::{PileUp, dw2};
pub use pole::{Footing, PoleCrash, PoleReading, Wreckers};
pub use rams::SHUT;
pub use rigged::Pulled;
pub use sections::Sectioned;
pub use seizing::Studded;
pub use shutter::{Shutter, ShutterReading, Worked};
pub use sled::{Rider, Sled, Wheel};
pub use supply::Supply;
pub use unheld::Toppled;
pub use workshop::{Instruments, Stand, Workshop};
pub use worn::{Worn, WornYard};
pub use wound::Wound;
pub use wreck::{DRIVEN, Wreck, WreckReading};
pub use yard::{FireYard, Part, Played, YardPart, YardReading};
