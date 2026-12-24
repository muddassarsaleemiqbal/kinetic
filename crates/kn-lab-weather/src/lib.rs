//! The weather lab (`--lab weather`, `weather.md` §8.2; plan 1.32): the weather's six benches in the game, to watch
//! the island's weather and to time it.
//!
//! - **Benches** (`1` to `6`): the 128 km island's weather as a map, skipped ahead by the hour or the day, with a
//!   river on its west plain that rises over its banks after rain and a 72-hour forecast for its ford; the sun
//!   and the sky over the map's centre, with parked pickups, their windscreens and air
//!   filters, a shed under solar panels, a road and a bridge deck under them; T2's mud site under the weather; a 45 m boom tip's and a 10 m mast's wind beside a cold-start stand and a wood in a gale;
//!   Scene D's town under lightning; and one of the monster scenes W1–W5.
//! - **Keys:** `C` steps benches 1 to 5 through clear weather, a storm front, a blizzard, freezing rain and a
//!   thunderstorm (the design's `W` flies the camera); `Tab` steps bench 6 through W1–W5 and `[` and `]` halve and
//!   double its scale (1 to 8 times, W1 and W5 to 2, as they carry T5); `T` skips an hour and `Shift+T` a day; `Space`
//!   pauses, and on W4 skips its day; `L` sends a live strike down on the town (benches 5 and 6);
//!   `K` cranks bench 4's cold-soaked diesels; `H` runs bench 6 on
//!   one thread and on ten and compares their hashes; `V` colours the map by pressure, by temperature under the cloud,
//!   by the ground's water, ice and snow, or by the rain and the storms; `R` builds the bench again. The camera flies
//!   as in the other labs (WASD, the right mouse button held to look, Q and E, Shift).
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn between
//!   the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than real time, so
//!   the frame rate shows what it costs. W4 skips a day only when
//!   asked, as a day's skip takes minutes until the speed pass.
//! - **Panel** (F3): the frame's time by side (the weather, the site's solve and terrain, the town's grid), a monster
//!   scene's weather budget (§5.2) in green or red, the weather at the map's centre, and each bench's own readings:
//!   the sun and the light, the ground's water, ice and snow, the boom tip's and the mast's wind against the crane's
//!   limit, what lightning did to the town and the thunder's delay. What a bench is still to carry is named there.
//! - **Drawing:** the map's 500 m cells as a relief a thousandth of its size (a lab unit is a kilometre), its height
//!   four times over, each cell coloured by the overlay and made again each second; the cranes' gauges as red posts;
//!   and each strike as a yellow bolt for half a second. South of the map's centre, larger than life, stand bench 2's
//!   yard, each roof, road and deck coloured by its temperature and frost, bench 3's braking lanes, snowplough, frosty bridges, avalanche and snowed-up pickups, bench 4's wood, and bench 5's masts,
//!   each read by pointing at it.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, the weather's
//! facade, synoptic and lightning crates, `kn-units`, `kn-geom` and `kn-math`.

mod avalanche;
mod benches;
mod bridge;
mod bursts;
mod fitted;
mod lanes;
mod map;
mod marks;
mod mast;
mod outlook;
mod overlay;
mod panel;
mod plot;
mod plough;
mod plugin;
mod reached;
mod readings;
mod river;
mod sim;
mod sky;
mod snowed;
mod stand;
mod tarped;
mod wire;
mod woods;
mod yard;

pub use benches::benches;
pub use plugin::WeatherLabPlugin;
