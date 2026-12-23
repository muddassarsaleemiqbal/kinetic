//! Impacts on built parts (`damage-wear-impacts.md`; plan 1.27), with no Bevy and no physics of its own: the
//! world's contacts give it the force and the work, and it says how a part gives way.
//!
//! - [`bay`]: a plate between its frames under a pressure spread over it, a slam's, by its own stretch (Jones).
//! - [`breaking`]: a breaker's point driven into concrete blow by blow, till a crack reaches the edge.
//! - [`closure`]: a door's latch, and the racked frame that jams it.
//! - [`handle`]: a door's pull handle, and the seals that push a shut door out.
//! - [`crush`]: a thin-walled tube folding progressively along its axis, its mean force and stroke (Wierzbicki and
//!   Abramowicz; Abramowicz and Jones), stronger at speed by Cowper and Symonds's law.
//! - [`dent`]: a panel's dent from the plastic work put into it, by its yield lines and membrane stretch, its tearing
//!   past its ductility, and a sharp punch's hole by shear plugging.
//! - [`cage`]: a panel's coarse deform cage that its dents, tears and holes are laid onto, which the render mesh
//!   hangs on and the collider follows.
//! - [`glazing`]: toughened glass that dices whole and laminated glass that cracks and holds until its interlayer
//!   tears (UN ECE R43), and either broken by its frame wrenched out of square.
//! - [`splitting`]: a wedge pushed into a log, and the crack that runs ahead of it.
//!
//! It depends only on `kn-units`, `kn-math` and `libm`.

pub mod bay;
pub mod breaking;
pub mod cage;
pub mod closure;
pub mod crush;
pub mod dent;
pub mod glazing;
pub mod handle;
pub mod splitting;

pub use breaking::{Bite, Breaking, Point};
pub use cage::{Binding, Cage};
pub use closure::{Catch, Latch, Opening};
pub use crush::{RateLaw, Tube};
pub use dent::{Character, Dent, Panel, Punch};
pub use glazing::{Glazing, Kind, Pane, Rebate};
pub use handle::{Handle, Seal};
pub use splitting::{Log, Wood};
