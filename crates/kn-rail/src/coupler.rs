//! Couplers and buffers between rail vehicles (`rail.md` §5), as force laws the solver's rows will carry in 1.14.
//!
//! - [`Draft`]: a preloaded friction spring, as both a buffer's ring spring and a knuckle's draft gear. Its loading
//!   and unloading curves are the classic description of friction draft gear and buffers in longitudinal train dynamics
//!   (Cole, "Longitudinal train dynamics", in Iwnicki, *Handbook of Railway Vehicle Dynamics*, 2006, ch. 9): the force
//!   climbs from its preload to its solid force over its stroke while it closes, and returns only a fraction of that
//!   while it opens, which is the share of the energy it gives back.
//! - [`Screw`]: the UIC screw coupling (EN 15566; UIC 520), tension only past its slack, breaking at 1.25 times its proof
//!   load; side buffers (EN 15551) are a [`Draft`] each.
//! - [`Knuckle`]: the AAR automatic coupler (AAR S-100, M-901E): free slack, then its draft gear either way, a shear
//!   load, and latching when two open knuckles meet.

mod draft;
mod knuckle;
mod screw;
#[cfg(test)]
mod tests;

pub use draft::{Draft, Stroke};
pub use knuckle::{Knuckle, TYPE_E, TYPE_F, latches};
pub use screw::Screw;
