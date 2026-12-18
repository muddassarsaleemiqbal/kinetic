//! The air and water's monster scenes AW1–AW6 (`air-water.md` §5; plan 1.24), each timed against its air-and-water
//! budget (§5.2) and hashed on one thread and ten (§6). Built so far: AW1, a hundred boats in a storm.

pub mod bench;
mod boat;
mod budget;
mod fleet;
mod shell;

pub use boat::{Boat, Class};
pub use budget::{AirWaterBudget, AirWaterKind};
pub use fleet::{Fleet, FleetSplit, storm};
pub use shell::{compartments, shell};
