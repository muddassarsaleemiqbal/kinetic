//! Macro delta baking (`terrain.md` §2.5): where a fine patch's ground has moved by 5 cm or more on average over a
//! 2 m macro cell, the mean change is kept on that macro cell, so a trench or a spoil heap stays visible from far
//! away with no fine patch loaded. The baked layer is for the view only: it never changes what the simulation reads.

mod layer;

#[cfg(test)]
mod tests;

pub use layer::{BAKE_THRESHOLD_MM, BakedLayer};
