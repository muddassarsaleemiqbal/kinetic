//! The damage lab (`--lab damage`, `damage-wear.md` §8.2; plan 1.29): the damage-and-wear monster scenes in the game,
//! to watch them and to time them. This first part is the design's bench 6, the monster preview; benches 1 to 5 (the
//! testing machine, the crash rig, the fatigue rig, the workshop bay and the fire bay) follow.
//!
//! - **Keys:** `Tab` the next scene (DW1 the collapse, DW2 the pile-up, DW3 the crane yard, DW4 the fleet, DW5 the
//!   fires, DW6 all at once); `[` and `]` halve and double its scale, 1 to 8 times; `R` builds it again; `T` skips
//!   thirty days of calendar time for its wear and fatigue, `Y` a year; `H` runs the scene's determinism check, its
//!   hash after two seconds on one thread and on ten (the frame waits for it). The camera flies as in the other labs.
//! - **Stepping:** every frame runs the scene's four 240 Hz steps for one 60 fps frame in full, so the frame rate shows
//!   what it costs; nothing is skipped to keep up.
//! - **Budget panel** (F3): the damage and wear crates' average and worst frame over the last 120 frames against the
//!   scene's budget (`damage-wear.md` §5.2), green within it and red past it; the physics' and the networks' share; what
//!   has happened in the scene; the last determinism check.
//! - **Drawing:** every body from the shape the solver collides and weighs, one mesh and one material per shape and
//!   colour, shared, so Bevy draws each kind instanced; a body taken out of the world (a blasted or buckled column)
//!   is hidden.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics` and
//! `kn-math`.

mod look;
mod panel;
mod plugin;
mod sim;

pub use plugin::DamageLabPlugin;
