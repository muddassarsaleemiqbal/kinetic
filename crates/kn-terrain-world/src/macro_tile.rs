//! Macro tiles: the coarse ground everywhere, at 2 m (`terrain.md` §2.4). Untouched ground is read straight from
//! them, so driving on it allocates nothing (§2.5).

mod map;
mod tile;

pub use map::MacroMap;
pub(crate) use map::Nodes;
pub use tile::{MACRO_CELLS_PER_TILE, MacroCell, MacroTile};

#[cfg(test)]
mod tests;
