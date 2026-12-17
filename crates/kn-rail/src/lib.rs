//! Wheel on rail (`docs/design/rail.md`; plan 1.13): the physics of a wheelset on track, with no bodies and no solver
//! (`traction` group, rank 12), as `kn-tyre` is the tyre's and `kn-track` the crawler's.
//!
//! - [`section`]: a wheel's or a rail's cross-section, drawn as `kn-align` lines and arcs and sampled finely.
//! - [`table`]: the rigid contact geometry of a wheelset on its rails against its lateral shift, computed once per
//!   pair of profiles: where each wheel touches, at what angle, on what rolling radius, and whether a second point
//!   touches at the flange; and the equivalent conicity from it.
//! - [`hertz`]: the elastic ellipse and its approach under a normal load.
//! - [`creep`]: the tangential creep force, Polach on Kalker, and the rail head's friction: dry, wet, leaves, sanded.
//!
//! Every model cites its published source; nothing is taken from any game. The `rail.md` §8 cases are tests beside
//! the models they check.

pub mod creep;
pub mod hertz;
pub mod section;
pub mod table;
