//! The track as a network (`docs/design/rail.md` §6; plan 1.13).
//!
//! Each [`Edge`] is a length of track on a `kn-align` alignment: its centreline in plan, its height, its cant and its
//! gauge, all by exact arc length. Edges meet at plain joints, end at buffer stops, or meet three at a turnout, whose
//! [`Switch`] sends a wheel from the toe down whichever leg its blades are set for. A [`Cursor`] is a wheel's place
//! on the network, `(edge, station, direction)`, and moves across the nodes as the wheel rolls, reporting a facing
//! switch with its points half thrown and a trailing switch run through against its blades.
//!
//! The crate knows nothing of bodies, contact or the world (`traction` group, rank 10): the world builder lays track
//! with it and `kn-rail` runs wheels on it.

pub mod cursor;
pub mod graph;

pub use cursor::{Cursor, Event, Heading};
pub use graph::{
    Bed, CheckRail, Crossing, Edge, EdgeEnd, EdgeId, End, Fault, Film, Frame, Heads, Joints, Leg, Lie, Link, Network,
    Roughness, Side, Switch, SwitchId, SwitchState,
};
