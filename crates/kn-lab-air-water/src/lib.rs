//! The air-and-water lab (`--lab air-water`): the air and water's monster scenes AW1–AW6 (`kn-stress`'s
//! `air_water`, `air-water.md` §5; plan 1.24) in the game, to watch and to time.
//!
//! - **Keys:** `1` to `6` pick the scene (the boats, the ship, the helicopters, the trucks, the aircraft, the coast);
//!   `[` and `]` halve and double its scale (1 to 8 times; the ship, the trucks and the coast to 2); `R` builds it
//!   again; `Space` pauses. The camera flies as in the other labs (WASD, the right mouse button held to look, Q and
//!   E, Shift).
//! - **Stepping:** every frame runs one 60 fps frame of the scene in full (four steps at 240 Hz), so the frame rate
//!   shows what the scene costs; nothing is skipped to keep up.
//! - **Budget panel** (F3): the air and water's own time over the last 120 frames against the scene's budget (§5.2),
//!   green within it and red past it; the physics' and the re-split's time; the sea's wave height; what the craft
//!   did.
//! - **Drawing:** every body from the shape the solver collides and weighs, one mesh and one material per shape and
//!   colour, shared; the sea's surface each frame where there is one; the ridge the aircraft fly over; the trucks'
//!   road with its ford and puddles.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics` and
//! `kn-math`.

mod look;
mod panel;
mod plugin;
mod scenery;
mod sim;

pub use plugin::AirWaterLabPlugin;
