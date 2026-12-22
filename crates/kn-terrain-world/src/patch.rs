//! Fine patches: 4 m squares of 0.125 m cells, made only where the ground has been changed (`terrain.md` §2.4, §2.5).

mod depths;
mod fine;
mod road;
mod snow;

pub use depths::Depths;
pub use fine::{FinePatch, PATCH_AREA, PUDDLE_MAX_NM};
pub use road::RoadFilm;
pub use snow::SnowCover;
