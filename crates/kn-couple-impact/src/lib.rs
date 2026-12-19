//! Impacts made real in the world (`damage-wear-impacts.md` §2.1, the crush row; plan 1.27).
//!
//! - [`zone`]: a crush zone on a body (a crash box, then the rail behind it, each a folding tube) against a rigid
//!   [`Barrier`]: each step it puts the solver a crush row whose cap is the tubes' rate-strengthened mean force at the
//!   depth reached and whose stroke is what is left of them, so a vehicle stops over a real crash pulse instead of in
//!   one step; once they bottom out the row is rigid. It counts the work the tubes take and the work the rigid stop
//!   takes, so a crash's energy can be audited.
//! - [`pair`]: a follower's front zone into a leader's rear zone, the two folding in series, the weaker first.
//! - [`intrusion`]: what the zone strikes as it folds: a cable pinched to earth, a core holed to the atmosphere, each a
//!   real element of its network.
//!
//! No Bevy.

pub mod intrusion;
pub mod pair;
pub mod zone;

pub use intrusion::{Intrusion, Struck};
pub use pair::Pair;
pub use zone::{Barrier, Stage, Zone};
