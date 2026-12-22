//! The world's terrain state: the macro ground, the fine patches and loose blocks made so far, and the blocks that
//! still have soil to settle.

mod cover;
mod hold;
mod store;

pub(crate) use hold::Held;
pub use store::World;
