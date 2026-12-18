//! Impacts on built parts (`damage-wear-impacts.md`; plan 1.27), with no Bevy and no physics of its own: the
//! world's contacts give it the force and the work, and it says how a part gives way.
//!
//! - [`crush`]: a thin-walled tube folding progressively along its axis, its mean force and stroke (Wierzbicki and
//!   Abramowicz; Abramowicz and Jones), stronger at speed by Cowper and Symonds's law.
//! - [`dent`]: a panel's dent from the plastic work put into it, by its yield lines and membrane stretch, its tearing
//!   past its ductility, and a sharp punch's hole by shear plugging.
//! - [`glazing`]: toughened glass that dices whole and laminated glass that cracks and holds until its interlayer
//!   tears (UN ECE R43).
//!
//! It depends only on `kn-units` and `kn-math`.

pub mod crush;
pub mod dent;
pub mod glazing;

pub use crush::{RateLaw, Tube};
pub use dent::{Character, Panel, Punch};
pub use glazing::{Glazing, Kind, Pane};
