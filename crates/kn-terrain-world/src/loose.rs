//! Loose blocks: 2 m squares of loose soil, counted in 625 µg ticks per kind and cell, made on the first deposit and
//! dropped once empty (`terrain.md` §2.4).

mod block;

pub(crate) use block::Heights;
pub use block::{BLOCK_AREA, LooseBlock};
