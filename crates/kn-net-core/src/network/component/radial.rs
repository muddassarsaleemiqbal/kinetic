//! The radial path: a part whose branches ([`crate::Branch`]) form a forest off the reference (a harness: a battery
//! feeding a bus, each circuit a fuse, a switch, a cable and its load) is solved by eliminating each tree from its
//! leaves, its linear branches reduced once a step and only its nonlinear branches (its rectifiers) iterated. Its
//! Newton iterations are the general solver's, so it reaches the same answer within that solver's tolerances, and the
//! elements commit as they always do.
//!
//! Anything else stays with the general solver (`component.rs`): a part with a loop, an element that does not declare
//! its branches, mechanical ports (their lines need the factorised Jacobian), a short step's solve, and any solve the
//! radial path hands on (see `solve.rs`). The DC harness spike measured the reduction (`kinetic-research/spikes/elec-c`,
//! scene C 7.9 to 8.8 times faster, within 1 µA and 0.12 µV of the general solver at every step, every fuse event
//! the same).

mod part;
mod plan;
mod solve;

pub(crate) use plan::{Plan, plan};
pub(crate) use solve::Work;
