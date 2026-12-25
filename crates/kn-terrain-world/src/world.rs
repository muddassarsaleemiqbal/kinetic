//! The world's terrain state: the macro ground, the fine patches and loose blocks made so far, and the blocks that
//! still have soil to settle.

mod apart;
mod cover;
mod hold;
mod roof;
mod scan;
mod shadow;
mod spot;
mod store;
mod surfaces;
mod table;

pub use apart::{CHANGE_REACH, Plot};
pub(crate) use hold::{Held, Slope, lies_table};
pub use hold::{Laid, Lying};
pub use roof::Roof;
pub use scan::Walk;
pub use shadow::Caster;
pub use spot::Spot;
pub use store::World;
