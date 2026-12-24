//! The weather's monster scenes W1–W5 (`weather.md` §5; plan 1.32): the weather over a 128 km island stepped at
//! 240 Hz with what it reaches through `kn-couple-weather`, the terrain scenes' ground and machines, Scene D's grid
//! under lightning, cranes' anemometers and a year skipped, each timed against its weather budget (§5.2). The lab's
//! (`--lab weather`) weathers are [`Scenario`]s and its benches [`WeatherBench`]es.

mod avalanche;
pub mod bench;
mod benches;
mod bridge;
pub(crate) mod budget;
mod cabs;
mod fells;
mod fittings;
mod laid_up;
mod lanes;
pub mod logs;
mod mast;
mod offshore;
mod parked;
mod plough;
mod posts;
mod river;
pub mod scenario;
mod shed;
mod snowed;
mod stand;
pub(crate) mod storm;
mod struck;
pub mod tarped;
mod town;
mod traffic;
pub mod woods;
mod yard;

pub use avalanche::Avalanche;
pub use benches::WeatherBench;
pub use bridge::{Bridge, Crossing, Run, Seen};
pub use budget::{WeatherBudget, WeatherKind};
pub use cabs::Driven;
pub use fittings::{Door, Fitted, Fittings, Headlamps, Hood, Powered, Warmed};
pub use laid_up::Boom;
pub use lanes::{Laid, Lanes};
pub use mast::{MAST, MastYard, PEOPLE, ROTORS, SAILS, Struck, TRUCKS, Thing};
pub use offshore::Offshore;
pub use parked::{Parked, Stood};
pub use plough::{Plough, Ploughing};
pub use posts::{Post, Reads};
pub use scenario::Scenario;
pub use shed::{Shed, load};
pub use snowed::{Lies, Morning, Snowed};
pub use stand::{Aid, Stand};
pub use storm::{Gauge, Grounded, Reached, Storm, StormSplit, round_trip};
pub use town::{Lines, Tally, Town};
pub use yard::{Hangs, Item, Stands, Yard};

#[cfg(test)]
mod tests;
