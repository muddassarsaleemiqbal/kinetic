//! Dust off the terrain (`air-water.md` §3.1, `air-water-atmosphere.md` §5.1).
//!
//! The terrain says what lies on top and how wet it is ([`bed`]), the caller what blows over it and what drives on it, and
//! [`Dust`] keeps the cloud: raised by the wind, by the wall jets under rotors and by wheels (`kn_dust::lifting`), carried off by the same
//! air (`kn_dust::cloud`). An engine draws it in ([`Dust::at`], for its air filter), and nobody sees through it
//! ([`Dust::lets_through`]). Over snow and water it is [`Skim`].

mod raise;
mod top;

pub use raise::{Blows, Dust, Skim, Wheel};
pub use top::bed;
