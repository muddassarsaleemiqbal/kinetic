//! The weather's seams into the rest of the world (`weather.md` §2; plan 1.32). Each module carries one seam, and
//! none keeps state the game must save but [`Feed`]'s, the snow it has laid and the roads under it, [`Gusts`]'s drift,
//! [`WindSea`]'s sea, [`River`]'s water, [`Rails`]' warmth and wet, [`Decks`]' water and ice and [`Taps`]' arcs, arresters and iced spans:
//!
//! - [`air`]: a weather sample as the sea-level offsets, humidity, 10 m wind and supercooled water `kn-atmo` samples, so
//!   engines, wings and sensors breathe the weather.
//! - [`terrain`]: the rain and the drying rate the terrain's puddles are stepped with, and a road's film as the per-patch
//!   film the terrain hands its contact queries.
//! - [`feed`]: once a second, the snowpack's depth and the road film laid into every loaded fine patch.
//! - [`roads`]: the roads and bridges where something drives, as warm, wet, frosted and iced as the sky makes them.
//! - [`gusts`]: the wind's turbulence and the storms' downbursts.
//! - [`grid`]: a lightning stroke on an overhead line, as an arc to earth on the AC network that its breakers clear.
//! - [`lie`]: the lie of the land as the wind meets it, crests that speed it up and rises that shelter what stands behind them.
//! - [`overhead`]: freezing rain's ice on an overhead line's spans, their tension and sag under it, and their parting.
//! - [`glaze`]: how that ice grows on any bar out in it, melts and weighs.
//! - [`pole`]: the wood poles those lines hang from, and how they come down one after another.
//! - [`boards`]: rain driven into an electrical box, and what its wet terminals leak to earth.
//! - [`hail`]: the stones that land on something while hail falls, the dents they leave and the glass they break.
//! - [`anemometer`]: a cup anemometer's reading anywhere, such as a crane's boom tip.
//! - [`rail`]: rain, dew, frost, snow and autumn leaves on the rail heads of the lines that keep them.
//! - [`drift`]: the wind drifting that snow into the lee of what stands over it, minute by minute.
//! - [`rusting`]: the air a part left out rusts in, the salt the sea's wind and the road's spray lay on it, and the rain
//!   and sun on its dirt and paint.
//! - [`sea`]: the sea the wind has raised off a coast, by how long it has blown and over how much water.
//! - [`rivers`]: rain and melt off the land above a river, the river it raises and the land that river floods.
//! - [`heated`]: a windscreen with wires in it that clear it, and the strip a crack leaves white.
//! - [`screen`]: rain, snow, frost and ice on a windscreen, how much is seen through it, and a demister.
//! - [`wiper`]: the wipers that sweep it, their motor's load, and blades frozen to the glass.
//! - [`window`]: a door's electric window, its cable, its anti-trap controller and the ice that holds it.
//! - [`beam`]: how far a driver sees by full and dipped beams, and the glare fog throws back.
//! - [`shade`]: the shadow of a wall, a tree or a building, and a road beside one.
//! - [`solar`]: the light a solar panel gets on its slope, past the snow on it, and how warm its cells run.
//! - [`filter`]: rain and snow drawn into an engine's air filter, and what they do to its breathing.
//! - [`cab`]: a cab's own climate, its sun, its open door and its heater off the engine's coolant.
//! - [`soak`]: the sun and the night sky on a machine's own heat network, panel by panel.
//! - [`lens`]: the same on a headlamp's lens, warmed by its lamp or not, and how much of its beam gets out.
//! - [`grille`]: snow and glaze in a radiator's grille or on louvres, and how much of them it shuts.
//! - [`front`]: all of these on a vehicle that drives, its wipers and lamps on its own harness.
//! - [`decks`]: rain and black ice on truck beds and plates, as the film a load on them slides by, and
//!   bridges as the roads' bridge surface ices them.

pub mod air;
pub mod anemometer;
pub mod beam;
pub mod boards;
pub mod bonnet;
pub mod cab;
pub mod decks;
pub mod drift;
pub mod fabric;
pub mod feed;
pub mod filter;
pub mod front;
pub mod glaze;
pub mod grid;
pub mod grille;
pub mod gritter;
pub mod gusts;
pub mod hail;
pub mod heated;
pub mod laden;
pub mod lens;
pub mod lie;
pub mod outdoors;
pub mod overhead;
pub mod pole;
pub mod rail;
pub mod rivers;
pub mod roads;
pub mod rusting;
pub mod screen;
pub mod sea;
pub mod shade;
pub mod soak;
pub mod solar;
pub mod tarp;
pub mod terrain;
pub mod tides;
pub mod window;
pub mod wiper;

#[cfg(test)]
mod testing;

pub use air::{AirWeather, air_weather, under_decks};
pub use anemometer::cup_wind;
pub use beam::{Beam, Sight};
pub use boards::Board;
pub use bonnet::Bonnet;
pub use cab::cooler::{Cooler, Cooling};
pub use cab::{Cab, CabSpec, Controls, Within};
pub use decks::{Deck, Decks, Spans};
pub use drift::{Blow, drift};
pub use feed::Feed;
pub use filter::WetFilter;
pub use front::{Drives, Front, Wired};
pub use grid::{LineTap, Taps, TapsSaved};
pub use grille::Grille;
pub use gritter::Gritter;
pub use gusts::{Gusts, GustsSaved};
pub use hail::Battered;
pub use heated::Heated;
pub use laden::{Laden, Pad, Shed};
pub use lens::{Lens, Light};
pub use lie::{Lie, lie};
pub use outdoors::outdoors;
pub use overhead::{Conductor, Overhead};
pub use pole::{Fall, Pole, Row};
pub use rail::{Rails, Wood};
pub use rivers::{Catchment, River};
pub use roads::{Roads, Stretch, Surface};
pub use rusting::{open_air, road_spray, sea_salt, weathered};
pub use screen::Screen;
pub use sea::{WindSea, fetch};
pub use shade::{Beside, slope};
pub use soak::{Day, Panel, Soaked};
pub use solar::Tilted;
pub use terrain::{ground_weather, road_film, terrain_weather};
pub use tides::Harbour;
pub use window::{Asks, Between, Lifts, Window};
pub use wiper::{Wash, Wiper};
