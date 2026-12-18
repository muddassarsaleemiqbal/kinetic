//! Corrosion of built parts (plan 1.28; `damage-wear-wear-faults.md` §3).
//!
//! - [`class`]: ISO 9223's atmospheric corrosivity classes and their first-year losses.
//! - [`layer`]: one metal layer's ISO 9224 power-law loss, grown by equivalent age.
//! - [`surface`]: a part's exposed surface: its metal, its finish, galvanic contact and the time skip.

pub mod class;
pub mod layer;
pub mod surface;

pub use class::{Alloy, Class};
pub use layer::Layer;
pub use surface::{Finish, Metal, Segment, Surface};
