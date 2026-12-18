//! Fine patches: 4 m squares of 0.125 m cells, made only where the ground has been changed (`terrain.md` §2.4, §2.5).

mod fine;
mod road;

pub use fine::{FinePatch, PATCH_AREA, PUDDLE_MAX_NM};
pub use road::RoadFilm;
