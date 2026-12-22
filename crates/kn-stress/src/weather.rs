//! The weather's monster scenes W1–W5 (`weather.md` §5; plan 1.32): the weather over a 128 km island stepped at
//! 240 Hz with what it reaches through `kn-couple-weather`, the terrain scenes' ground and machines, Scene D's grid
//! under lightning, cranes' anemometers and a year skipped, each timed against its weather budget (§5.2). The lab's
//! (`--lab weather`) weathers are [`Scenario`]s and its benches [`WeatherBench`]es.

pub mod bench;
mod benches;
pub(crate) mod budget;
pub mod scenario;
pub(crate) mod storm;
mod town;

pub use benches::WeatherBench;
pub use budget::{WeatherBudget, WeatherKind};
pub use scenario::Scenario;
pub use storm::{Gauge, Grounded, Storm, StormSplit, round_trip};
pub use town::{Lines, Tally, Town};
