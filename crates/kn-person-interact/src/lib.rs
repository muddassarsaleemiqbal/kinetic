//! The person's hands on the world (`docs/design/person-motion-interaction.md` §2.2, §3; plan 1.34), as laws on plain
//! numbers.
//!
//! - [`reach`]: a hand onto a grip: the arm's seven-joint solution (`kn-person-motion`'s limb), and past the arm's
//!   reach a lean of the torso about the lumbar joint by damped least squares (Buss 2004), refused beyond it.
//! - [`grip`]: what a hand can pull, turn and hold (ISO 11228, NASA-STD-3001, as the design gives them), wet and icy
//!   holds, the climb assist, and the rendered hand's pose.
//! - [`wheel`]: a steering wheel turned hand over hand, each hand re-gripping past 140° from home.
//! - [`cab`]: whether a body passes a cab's opening, crouched or crawling, and a locked or blocked door.
//! - [`climb`]: three points of contact on a ladder, one limb moving at a time, the grips' load against their caps.
//! - [`carry`]: the carried mass's bands (NIOSH, ISO 11228-1): one hand, two, braced, or refused.
//! - [`push`]: the sustained push, the lesser of the muscles' (Snook & Ciriello 1991) and the boots' friction.
//! - [`probe`]: a meter's reading across a source through its own input resistance.
//!
//! The crate is on the foundation, the body and the motion crate (`person` group, rank 13): no world and no solver.
//! `kn-couple-person` turns grips into bounded rows between a hand and a control and reads the world back.

pub mod cab;
pub mod carry;
pub mod climb;
pub mod grip;
pub mod probe;
pub mod push;
pub mod reach;
pub mod wheel;
