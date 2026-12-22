//! Losing balance, falling and getting up (`person-body-balance.md` §4.1, §4.2, §4.4) as a state machine on integer
//! steps.
//!
//! The person falls only when physics says they cannot recover: the capture point escaped beyond reach for 80 ms, a
//! landing too fast for the legs, or a knock that changes the trunk's velocity by more than 2.2 m/s or spins it past
//! 5 rad/s. Falling keeps the joints at a sixth of their standing stiffness with damping ratio 0.7, so the body
//! braces rather than flops. Once the kinetic energy stays under 0.15 J/kg for 0.35 s the person lies still, reads
//! which way up they are, and gets up in stages: roll to prone if face up, push up onto hands and knees, then
//! half-kneel and stand, back to standing when the centre of mass is at 85 % of its standing height and the capture
//! point is inside the feet. Pinned with no upward progress for 3 s, they ask to be helped clear.
//!
//! Every duration is a count of steps at the caller's rate, so the same inputs give the same states.

mod machine;

pub use machine::{Fall, GOOD, Mode, Sense, Stage, State};

#[cfg(test)]
mod tests;
