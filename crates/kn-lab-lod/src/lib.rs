//! The level of detail lab (`--lab lod`, `lod.md` §7.2; plan 1.41): what the simulation reduces while nobody is near
//! it, and how it wakes, to watch and to time.
//!
//! - **Benches** (their numbers are the design's): `1`, a car simplified as you fly 3 km off and made whole again as
//!   you come back, beside its twin that never changes, with what is different between them on the panel; `2`, a
//!   200-bus town whose streets are reduced to exact equivalents and woken as you fly over them or bring a line down;
//!   `3`, monster scene L2, the 100,080-part road train met from 4 km, boarded, a part taken out, a wagon's end
//!   broken off, and left again; `4`, L3, fifty working machines on one site; `5`, monster scene L4, the 5,000-bus town with a hundred vehicles under a
//!   thunderstorm, and beside it `6`, L1, a town of a thousand cars, and `7`, L5, all of them at once.
//! - **Keys:** in a town `F` flashes the line nearest the camera over, one phase to earth, and `Shift+F` all three
//!   phases; `P` has the player be the camera, or go their own way (through the town, or from the car and back), and
//!   at the train has the camera go with the player or stay; `N`, held at the train, the cars or L5, runs ten frames
//!   for one, so the player is there in seconds; `C`, at the site, sets a camera down where you look and `G` turns the flow view there, and each holds what it is on whole; `V` colours what is drawn by its tier, by how it stands (live
//!   streets, loaded welds) or by how often it is stepped; `[` and `]` halve and double benches 3 and 5's scale (1 to
//!   8); `H` runs the bench on one thread and on ten and compares their hashes; `R` builds it again; `Space` holds
//!   it. The camera flies as in the other labs.
//! - **Stepping:** the town goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn
//!   between the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than
//!   real time.
//! - **Panel** (F3): the frame's time and the reducing and waking in it against its scene's budget; the streets
//!   reduced, the strikes and how many of them woke a street, the breakers' trips, the cars charging and at what rate
//!   each is stepped, and the gensets' output; or the train's tier, where the visit stands, what it holds, its worst
//!   weld and its builds.
//! - **Drawing:** in a town a lab unit is ten metres: a street is a bar, its breaker a block at its head, its vehicles
//!   boxes beside it, an arc a yellow bolt while it burns. The train is drawn a metre to a unit, every body of it at
//!   every tier, its wheels on the road and stakes every 50 m along it. Its hydraulics and harness are only read.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics` and
//! `kn-math`.

mod benches;
mod look;
mod panel;
mod plugin;
mod sim;

pub use benches::benches;
pub use plugin::LodLabPlugin;
