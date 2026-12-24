//! The terrain lab's benches (`terrain.md` §9.2, plan 1.10): small sites built to be watched and played with in
//! `--lab terrain`, each a [`Site`](super::Site) like the monster scenes, so the lab steps, saves and checks them the
//! same way. The lab itself (`kn-lab-terrain`) draws them; nothing here knows of Bevy.

mod banks;
mod blades;
mod dammed;
mod gate;
mod ground;
mod hillside;
mod hoist;
mod hoppers;
mod lifts;
pub(crate) mod loading;
mod navvy;
mod paved;
mod pick;
mod plates;
mod press;
mod pulled;
mod rain;
mod shear;
mod shored;
mod shovel;
mod slopes;
mod spade;
mod stands;
mod stony;
mod stumps;
mod tester;
mod tipped;

pub use pick::{Bench, Cabs, Hold, Wetness};
pub use stumps::told;
pub use tester::{Dials, Setting};
