//! The terrain lab (`--lab terrain`, `terrain.md` §9.2; plan 1.10): the benches of the deformable ground in the
//! game, to watch the soil and to time it.
//!
//! - **Benches** (`1` to `9`, and `0`): plates on the eight soils, one pressed, drawn back and pressed again beside Bekker's
//!   pressure and one drawn along beside Janosi and Hanamoto's shear, both charted as they go (`chart`); a tractor's driven tyre and a crawler's tracks tested on sand, loam, mud, peat and snow; a crawler excavator digging a trench on its own engine and oil; a dozer,
//!   a plough and a ripper side by side; an outrigger and a mat under one load, and cut faces in sand and clay; one
//!   of the monster scenes T1–T6; a cloudburst on heaps of sand, loam and clay, with a stream let out on top of each and
//!   the ground's own water coming up in their pits; the
//!   T1's excavator, on ideal drives, in clay full of boulders, which `X` digs up too, and beside it a digger with a
//!   hydraulic breaker at the ones too big for a bucket and one with a grapple that lays them in a row; a hand shovel digging a trench as fast as
//!   a person does, with a person's strength; and buckets of sand, loam, sticky clay and slurry tipped out and shaken.
//! - **Keys:** `Tab` steps bench 1's chart through the soils and bench 6 through T1–T6 and `[` and `]` halve and double its scale (1 to 8 times, T5 to 2);
//!   `M` makes a bench's own ground dry, moist or saturated (benches 1, 2, 5 and 7; the others keep their scene's); `V`
//!   colours the ground by its soil, its wetness, its height or the pressure it remembers; `T` draws the forces on
//!   every body as arrows; `F` steps the machine the camera follows; `X`, held, digs the ground under the pointer and `C`, held, lays that soil
//!   down there, to lead water off or bank it up; `P` starts bench 7's pumps and stops them; `R` builds
//!   the bench again. The camera flies as in the other labs (WASD, the right mouse button held to look, Q and E,
//!   Shift), and on bench 6 it is carried with the first machine as it drives.
//! - **By hand:** bench 3's excavator is worked by its levers (`levers`): the arrows swing the house and push the stick out
//!   and in, `I` and `K` raise and lower the boom, `J` and `L` curl and open the bucket, `Y` and `H` drive ahead and back
//!   and `B` and `N` turn. Any of them takes the levers; `G` gives them back to the operator, who tips what is in the
//!   bucket, drives back to the trench and digs on. `U` leaves it out over a frosty weekend, with Shift over a hot one, and
//!   its oil is as cold or as warm as that makes it. `Enter` works its centre joint, which its tracks' oil goes down through, a season
//!   with sand on it. Bench 15, `;`, is a wheel loader's: `Y` and `H` drive it ahead and back, `B` and `N`
//!   turn its wheel, `I` and `K` lift and lower its arms and `J` and `L` roll its bucket back and tip it; `G` has its driver
//!   come back to the pile and load on. `9` again is bench 19, where somebody digs a hole with a shovel, and `;` again is bench 17, where he fills a truck over its side, which hauls each load round, tips it and comes back. Bench 8's digger with the breaker goes the same way, `Z` its
//!   pedal, and `O` goes to the one with the grapple, which `Z` closes and Shift with it opens.
//!   Bench 4's dozer's blade follows a laser when `L` switches it on, to the level it stands at then; `O` kicks the laser's tripod, which
//!   shuts its beam, and sets it up again.
//!   Bench 2's testers go by their dials (`dials`): `I` and `K` put load on and take it off, `J` and `L` let air out of
//!   the tyres and pump them up, `Y` and `H` raise and lower the slip they are driven at.
//! - **Point and read:** the pointer over the ground reads that cell (soil, height, loose soil, wetness, remembered
//!   pressure, water and snow), over a body its size, mass, speed and the forces on it.
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn between
//!   the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than real time, so
//!   the frame rate shows what it costs.
//! - **Panel** (F3): the frame's time by side (the multibody solve, the terrain's phases, the ground's own step),
//!   against a monster scene's terrain budget (§7.2) in green or red; whether the soil's ledger balances; and each
//!   machine's own account of its work.
//! - **Drawing:** every body from the shape the solver collides and weighs; the ground as a height field read from the
//!   terrain's own surface (solid and loose) round the bodies and the ground they have made, or round the machine
//!   followed where that is wider than is drawn, made again twice a second; and the soil in flight as small cubes.
//!   Running water is drawn over the ground at its own depth, brown with the soil in it (`water`).
//!   Colours are picked in sRGB and the camera exposed for the sun (`palette`).
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics`, the
//! terrain's soil and world crates, `kn-units` and `kn-math`.

mod arrows;
mod benches;
mod chart;
mod dials;
mod extent;
mod follow;
mod ground;
mod hover;
mod laser;
mod levers;
mod loader;
mod look;
mod palette;
mod panel;
mod plugin;
mod pumps;
mod sim;
mod water;

pub use benches::benches;
pub use plugin::TerrainLabPlugin;
