//! The network's edges, nodes and switches, and the track's frame at any station.
//!
//! The frame follows the alignment (`kn-align`): the tangent climbs at the profile's grade, and the cant rolls the
//! frame about it so the running plane tilts towards the curve's centre (EN 13803:2017 §6.2; Esveld, *Modern Railway
//! Track*, 2nd ed., 2001, §2.4).

mod bed;
mod diamond;
mod edge;
mod frog;
mod heads;
mod joints;
mod network;
mod rough;
mod slew;
#[cfg(test)]
pub(crate) mod tests;

pub use bed::Bed;
pub use edge::{Edge, Frame};
pub use heads::{Film, Heads};
pub use joints::Joints;
pub use network::{
    CheckRail, Crossing, EdgeEnd, EdgeId, End, Fault, Leg, Link, Network, Side, Switch, SwitchId, SwitchState,
};
pub use rough::{Lie, Roughness};
