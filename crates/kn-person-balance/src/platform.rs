//! Standing on a moving support (`person-body-balance.md` §2.2): the pendulum in the support's own frame.
//!
//! In a frame moving with the support, the centre of mass feels the effective gravity `g_eff = g − a_plat(x_c)`, the
//! support point's acceleration at the centre of mass's offset, centripetal and Coriolis terms included. The person
//! leans along `−g_eff` (clamped to 30° from vertical, so a wild roll makes them brace or fall rather than walk on the
//! wall), and the boots need a friction coefficient of at least `|a_h| / g` to hold.
//!
//! The support's solved acceleration is fed forward only where it has lasted 40 ms, then low-passed at 4 Hz
//! ([`Gate`]): a one-step spike (a bucket striking rock) is already in the centre of mass's relative velocity, so in
//! the capture point, and feeding it forward as well would count it twice (`prevalidate-person.md` §2.3).

mod effective;
mod gate;
mod ride;

pub use effective::{Support, effective_gravity, slips, up_axis};
pub use gate::Gate;
pub use ride::{Facing, RideOutcome, ride};

#[cfg(test)]
mod tests;
