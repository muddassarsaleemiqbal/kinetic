//! Impacts made real in the world (`damage-wear-impacts.md` §2.1, the crush row; plan 1.27).
//!
//! - [`zone`]: a crush zone on a body (a crash box, then the rail behind it, each a folding tube) against a rigid
//!   [`Barrier`]: each step it puts the solver a crush row whose cap is the tubes' rate-strengthened mean force at the
//!   depth reached and whose stroke is what is left of them, so a vehicle stops over a real crash pulse instead of in
//!   one step; once they bottom out the row is rigid. It counts the work the tubes take and the work the rigid stop
//!   takes, so a crash's energy can be audited.
//! - [`pair`]: a follower's front zone into a leader's rear zone, the two folding in series, the weaker first.
//! - [`nose`]: a car's front of two rails and a bumper across them, against a post that may stand off its middle.
//! - [`intrusion`]: what the zone strikes as it folds: a cable pinched to earth, a core holed to the atmosphere, a hose squashed
//!   and cut, a cable drawn out until it breaks, each a
//!   real element of its network.
//! - [`panel`]: a panel on a box body's face, dented by the blows the world's contacts give it, its dents and holes the
//!   body's collision shape.
//! - [`closure`]: a hinged door's latch, which bursts past its strength, the handle that lifts it, the seals it shuts
//!   against, and the racked frame that jams it.
//! - [`breach`]: what lets the water into a hull: torn sheets, broken panes, doors and hatches as far as they stand open.
//! - [`racked`]: a window's frame leaning and winding with the parts its corners are on, until its pane breaks.
//!
//! No Bevy.

pub mod breach;
pub mod closure;
pub mod intrusion;
pub mod nose;
pub mod pair;
pub mod panel;
pub mod racked;
pub mod zone;

pub use breach::{Breaches, Frame, Way};
pub use closure::Closure;
pub use intrusion::{Intrusion, Struck, squashed};
pub use nose::{Built, Nose, Post};
pub use pair::Pair;
pub use panel::{Before, Fascia};
pub use racked::Racked;
pub use zone::{Barrier, Stage, Zone};
