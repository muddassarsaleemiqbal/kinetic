//! Corrosion of built parts (plan 1.28; `damage-wear-wear-faults.md` §3).
//!
//! - [`air`]: the rate and class the air itself gives, from its warmth, damp, sulphur and salt.
//! - [`class`]: ISO 9223's atmospheric corrosivity classes and their first-year losses.
//! - [`grime`]: the dust, mud, salt and soot on a part, the rain that washes them, and its paint fading in the sun.
//! - [`layer`]: one metal layer's ISO 9224 power-law loss, grown by equivalent age.
//! - [`surface`]: a part's exposed surface: its metal, its finish, galvanic contact and the time skip.

pub mod air;
pub mod class;
pub mod grime;
pub mod layer;
pub mod surface;

pub use air::{Air, TOWN};
pub use class::{Alloy, Class};
pub use grime::{Grime, Looks, Water};
pub use layer::Layer;
pub use surface::{Finish, Metal, Segment, Surface};
