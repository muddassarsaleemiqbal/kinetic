//! The coupling between the terrain and the multibody world (`docs/design/terrain.md` §6; plan 1.10): soft ground's
//! support as one elastoplastic row per pad, so a stiff soil never rings a light wheel at 240 Hz and a heavy load
//! yields onto Bekker's virgin curve without floating above firm clay; a tool's lip as a resisting row capped at
//! Reece's draft, so a weak drive stalls against the bank and a strong one cuts at its own speed; the soil it cuts
//! comes out of the bank into a ledger at its exact mass, and rides on its body as a payload;
//! and a rigid body rests on the ground's columns through one-sided rows and Coulomb's friction.

mod cutter;
mod load;
mod pad;
mod rest;
mod take;

pub use cutter::Cutter;
pub use load::Load;
pub use pad::{Ground, Pad};
pub use rest::Rest;
pub use take::{Taken, take};
