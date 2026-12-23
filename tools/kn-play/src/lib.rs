//! The agent player's side of the line (plan, section 13.3): the game started as a background app ([`Game`]), and the
//! commands sent to it. `kn-play` plays a script with it; `kn-visual-check` films every lab with it.

mod bundle;
mod game;
mod stale;

pub use game::{Game, Options, benches};
