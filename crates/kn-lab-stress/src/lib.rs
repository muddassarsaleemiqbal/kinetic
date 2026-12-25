//! The stress lab (`--lab stress`): the core stress gate's monster scenes (`kn-stress`, plan section 17) in the game,
//! to watch and to time.
//!
//! - **Keys:** `1` to `9` pick the scene (A's machine and its monster, B's fleet, B's pickups, C, D, E, F, G), `0` scene H, the pile, and `-` scene I, the train;
//!   `[` and `]` halve and double its scale (1 to 8 times, scene I to 2); `R` builds it again from its seed. The camera flies as in the other labs (WASD, the
//!   right mouse button held to look, Q and E, Shift).
//! - **Stepping:** the world goes on in beats of a sixtieth of a second, four 240 Hz steps, in full, and is drawn between
//!   the last two (`kn_shell::beat`). A bench whose beat costs more than there is time for goes slower than real time, so
//!   the frame rate shows what it costs.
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
