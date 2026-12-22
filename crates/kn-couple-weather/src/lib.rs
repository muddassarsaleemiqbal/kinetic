//! The weather's seams into the rest of the world (`weather.md` §2; plan 1.32). Each module carries one seam, and
//! none keeps state the game must save but [`Feed`]'s record of the snow it has laid, [`WindSea`]'s sea and
//! [`Decks`]' water and ice:
//!
//! 1. [`air`]: a weather sample as the sea-level offsets, humidity, 10 m wind and supercooled water `kn-atmo` samples,
//!    so engines, wings and sensors breathe the weather.
//! 2. [`terrain`]: the rain and the drying rate the terrain's puddles are stepped with, and a cell's road film as the
//!    per-patch film the terrain hands its contact queries.
//! 3. [`feed`]: once a second, the snowpack's depth and the road film laid into every loaded fine patch.
//! 4. [`grid`]: a lightning stroke on an overhead line, as an arc to earth on the AC network that its breakers clear.
//! 5. [`anemometer`]: a cup anemometer's reading anywhere, such as a crane's boom tip.
//! 6. [`rail`]: a rail head's state for its adhesion, wet under rain, dew, ice or snow, from the cover where it runs.
//! 7. [`drift`]: the wind drifting that snow into the lee of what stands over it, minute by minute.
//! 8. [`sea`]: the sea the wind has raised off a coast, by how long it has blown and over how much water.
//! 9. [`decks`]: rain and black ice on truck beds and plates, as the film a load on them slides by.

pub mod air;
pub mod anemometer;
pub mod decks;
pub mod drift;
pub mod feed;
pub mod grid;
pub mod rail;
pub mod sea;
pub mod terrain;

#[cfg(test)]
mod testing;

pub use air::{AirWeather, air_weather};
pub use anemometer::cup_wind;
pub use decks::{Deck, Decks};
pub use drift::{Blow, drift};
pub use feed::Feed;
pub use grid::{LineTap, Taps, TapsSaved};
pub use rail::{Line, rail_head};
pub use sea::{WindSea, fetch};
pub use terrain::{road_film, terrain_weather};
