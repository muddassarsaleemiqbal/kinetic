//! A wheel's place on the network and its move across the nodes (`rail.md` §6.2, §7).
//!
//! A cursor rolls along its edge; at an end it takes whatever the end meets. At a plain joint it carries on into the
//! next edge. At a buffer stop it stops. At a turnout's toe (facing) it takes the leg the blades are set for, and
//! with the blades half thrown or bent it stops at the toe and reports the split, which derails the wheel. Coming
//! from a leg (trailing) it always reaches the toe, a wheel forcing the blades over if they are set for the other
//! leg, and it reports that run-through so the caller can damage the switch.

mod roll;
#[cfg(test)]
mod tests;

pub use roll::{Cursor, Event, Heading};
