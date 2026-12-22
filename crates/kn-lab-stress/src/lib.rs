//! The stress lab (`--lab stress`): the core stress gate's monster scenes (`kn-stress`, plan section 17) in the game,
//! to watch and to time.
//!
//! - **Keys:** `1` to `9` pick the scene (A, B's fleet, B's pickups, C, D, E, F, G, H) and `0` scene I, the train;
//!   `[` and `]` halve and double its scale (1 to 8 times, scene I to 2); `R` builds it again from its seed. The camera flies as in the other labs (WASD, the
//!   right mouse button held to look, Q and E, Shift).
//! - **Stepping:** every frame runs the scene's world steps for one 60 fps frame in full (four at 240 Hz), so the
//!   frame rate shows what the scene costs; nothing is skipped to keep up.
//! - **Budget panel** (F3, with the overlay): each budget line of section 17.3 over the last 120 frames, green
//!   within budget and red past it; the frame's time by solver (physics, networks, coupling); the scene's size and
//!   what has happened in it.
//! - **Drawing:** every body from the shape the solver collides and weighs, one mesh and one material per shape and
//!   colour, shared, so Bevy draws each kind instanced.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell`, `kn-stress`, `kn-physics` and
//! `kn-math`.

mod benches;
mod look;
mod panel;
mod plugin;
mod sim;

pub use benches::benches;
pub use plugin::StressLabPlugin;
