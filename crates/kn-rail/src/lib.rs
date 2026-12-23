//! Wheel on rail (`docs/design/rail.md`; plan 1.13): the physics of a wheelset on track, with no bodies and no solver
//! (`traction` group, rank 12), as `kn-tyre` is the tyre's and `kn-track` the crawler's.
//!
//! - [`section`]: a wheel's or a rail's cross-section, drawn as `kn-align` lines and arcs and sampled finely.
//! - [`profile`]: the S1002 wheel and the 60E1 rail, and where a gauge puts the rails.
//! - [`table`]: the rigid contact geometry of a wheelset on its rails against its lateral shift, computed once per
//!   pair of profiles: where each wheel touches, at what angle, on what rolling radius, and whether a second point
//!   touches at the flange; and the equivalent conicity from it.
//! - [`hertz`]: the elastic ellipse and its approach under a normal load.
//! - [`creep`]: the tangential creep force, Polach on Kalker, and the rail head's friction: dry, wet, leaves, sanded.
//! - [`derail`]: Nadal's limit and the flange's climb past it, and the fastening's set that widens the gauge.
//! - [`flat`]: wheel flats worn by locked slides, and the dip they put in the contact.
//! - [`hotbox`]: an axle box's bearing that fails, runs hot and burns its axle off.
//! - [`level`]: a level crossing's lights and barriers, by when its train is due.
//! - [`worn`]: the profile a wheel wears to as it rolls, and the lathe that turns it again.
//! - [`coupler`]: buffers, screw couplings and AAR knuckles with their draft gear, as force laws.
//! - [`overhead`]: the contact line over an electric railway, and [`pantograph`]: what runs along it.
//!
//! Every model cites its published source; nothing is taken from any game. The `rail.md` §8 cases are tests beside
//! the models they check.

pub mod buckle;
pub mod coupler;
pub mod creep;
pub mod derail;
pub mod flat;
pub mod hertz;
pub mod hotbox;
pub mod level;
pub mod overhead;
pub mod pantograph;
pub mod profile;
pub mod section;
pub mod table;
pub mod worn;
