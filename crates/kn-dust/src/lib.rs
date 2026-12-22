//! Dust off dry ground (`air-water.md` §3.1, `air-water-atmosphere.md` §5.1).
//!
//! - [`lifting`]: how hard air has to blow over a bed before its grains hop, what they knock loose, and what a wheel throws up.
//! - [`cloud`]: the puffs that carry it off on the wind, spread, settle, and hide what lies behind them.
//!
//! The ground under it and the air over it are the caller's (`kn-couple-dust`).

pub mod cloud;
pub mod lifting;

pub use cloud::{Cloud, Puff};
pub use lifting::{Bed, Loose, over_ground, under_a_jet, wheels};
