//! The terrain world (`terrain.md` §2, §4.3, §6.5; plan 1.08): the macro ground everywhere, fine 0.125 m patches
//! made only where the ground changes, loose soil in whole 625 µg ticks, and the repose relaxation that settles it,
//! exact in mass and the same on any number of threads.

mod bake;
mod cave;
mod coord;
mod directory;
mod fill;
mod loose;
mod macro_tile;
mod parcel;
mod patch;
mod press;
mod relax;
mod save;
mod spread;
mod stow;
mod strata;
mod worked;
mod world;

pub use bake::{BAKE_THRESHOLD_MM, BakedLayer};
pub use cave::{Bearing, GRAVITY, MARCH, Shore, bear_pass, cave_pass, stable_height};
pub use coord::{
    BLOCK_CELLS, BlockKey, CELL, CellPos, DIRS, Dir, PATCH_CELLS, PatchKey, TileKey, UNIT, UNITS_PER_CELL,
};
pub use directory::Directory;
pub use fill::{Fill, Layer, Packed};
pub use loose::{BLOCK_AREA, LooseBlock};
pub use macro_tile::{MACRO_CELLS_PER_TILE, MacroCell, MacroMap, MacroTile};
pub use parcel::{Parcel, ParcelId, advance_parcels};
pub use patch::{Depths, FinePatch, PATCH_AREA, PUDDLE_MAX_NM, RoadFilm, SnowCover};
pub use press::{PRESSURE_HIGH, PRESSURE_LOW, as_remembered};
pub use relax::{SETTLE, START_MARGIN, relax_pass};
pub use save::{REGION_PATCHES, RegionKey, SaveError};
pub use spread::{least, most};
pub use stow::Stowed;
pub use strata::Strata;
pub use worked::{Design, Worked};
pub use world::{CHANGE_REACH, Caster, Laid, Lying, Plot, Roof, Spot, Walk, World};
