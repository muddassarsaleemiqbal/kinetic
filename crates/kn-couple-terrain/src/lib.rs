//! The coupling between the terrain and the multibody world (`docs/design/terrain.md` §6; plan 1.10): soft ground's
//! support as one elastoplastic row per pad, so a stiff soil never rings a light wheel at 240 Hz and a heavy load
//! yields onto Bekker's virgin curve without floating above firm clay.

mod pad;

pub use pad::{Ground, Pad};
